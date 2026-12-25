/* SPDX-License-Identifier: MIT */
/* IOSurface.kext as the driver meets it, after the functions of the 27.3 kernel collection it is named for. Its lock is one mutex for each
 * surface, and a thread that takes one it has is a panic there and a failure here. */
#ifndef IOSURFACE_MODEL_H
#define IOSURFACE_MODEL_H
#include "GpuHost.h"
#include <atomic>
#include <list>
#include <mutex>
#include <thread>

class IOSurface;
using DeviceCacheControl=void (*)(void *,class IOSurfaceDeviceCache *,unsigned,unsigned long long,unsigned long long);

class SurfaceLock {
    std::mutex mutex_;
    std::atomic<std::thread::id> owner_{};
public:
    void lock()
    {
        if(owner_==std::this_thread::get_id()) {
            std::puts("panic: a surface's lock is unexpectedly owned by the thread that takes it");
            std::_Exit(1);
        }
        mutex_.lock();owner_=std::this_thread::get_id();
    }
    void unlock() {owner_=std::thread::id();mutex_.unlock();}
};

class IOSurfaceDeviceCache final:public OSObject {
    std::atomic<int> references_=1;
    DeviceCacheControl control_=nullptr;
public:
    IOSurface *const surface;
    void *const accelerator;
    const unsigned buffer,plane;
    IOSurfaceDeviceCache(IOSurface *s,void *a,unsigned b,unsigned p):surface(s),accelerator(a),buffer(b),plane(p) {}
    void setControlFunc(void *,DeviceCacheControl f) {control_=f;}
    void retain() {++references_;}
    void release() override;
    void call(unsigned operation,unsigned long long argument=0) {if(control_)control_(accelerator,this,operation,argument,0);}
};

class IOSurface final:public OSObject {
    std::atomic<unsigned> moving_=0;                   /* the current cache is being waited for, without the lock */
    using Caches=std::list<IOSurfaceDeviceCache *>;
    Caches retained() {for(auto *c:caches)c->retain();return caches;}
    void settled() {while(moving_) {lock.unlock();std::this_thread::yield();lock.lock();}}
    /* With the lock held, as on return. */
    void synchronize_device_caches(bool writes)
    {
        settled();
        if(IOSurfaceDeviceCache *cache=current) {
            cache->retain();current=nullptr;++moving_;
            lock.unlock();
            cache->call(0);cache->call(2,!writes);cache->call(3);
            lock.lock();
            --moving_;
        } else if(writes) {
            const Caches all=retained();
            lock.unlock();
            for(auto *c:all) {c->call(2);c->call(3);}
            lock.lock();
        }
    }
public:
    enum Purge {NonVolatile,Volatile,Empty,KeepCurrent};   /* IOSurfacePurgeabilityState */
    SurfaceLock lock;
    IOMemoryDescriptor *memory;
    uint64_t offset,bytes;
    std::set<void *> visible;                          /* the tasks that may look it up */
    std::atomic<int> references=0;                     /* beyond its maker's */
    IOSurfaceDeviceCache *current=nullptr;             /* not retained */
    bool memory_valid=true;                            /* and not only what the current cache's device has */
    Caches caches;
    IOSurface(IOMemoryDescriptor *m,uint64_t o,uint64_t b,std::set<void *> v):memory(m),offset(o),bytes(b),visible(std::move(v)) {}
    void retain() {++references;}
    void release() override {--references;}

    IOSurfaceDeviceCache *findDeviceCache(void *accelerator,unsigned buffer,unsigned plane)
    {
        lock.lock();
        IOSurfaceDeviceCache *found=nullptr;
        for(auto *c:caches)if(c->accelerator==accelerator && c->plane==plane)found=c;
        if(found)found->retain();
        else {retain();caches.push_front(found=new IOSurfaceDeviceCache(this,accelerator,buffer,plane));}
        lock.unlock();
        return found;
    }
    void lockSurface(bool writes) {lock.lock();synchronize_device_caches(writes);lock.unlock();}
    Purge setPurgeable(Purge state)
    {
        static constexpr IOOptionBits memory_state[]={kIOMemoryPurgeableNonVolatile,kIOMemoryPurgeableVolatile,kIOMemoryPurgeableEmpty,
            kIOMemoryPurgeableKeepCurrent};
        lock.lock();
        IOOptionBits old=0;
        memory->setPurgeable(memory_state[state==Volatile && current && !memory_valid?Empty:state],&old);
        const bool lost=old==kIOMemoryPurgeableEmpty;
        if(!lost || (state!=NonVolatile && state!=KeepCurrent)) {
            const Caches all=retained();
            lock.unlock();
            for(auto *c:all) {c->call(7,memory_state[state]);c->call(3);}
            lock.lock();
        } else if(IOSurfaceDeviceCache *cache=current;caches.empty()) {
            if(cache) {cache->retain();cache->release();}
        } else {
            if(cache)cache->retain();
            const Caches all=retained();
            lock.unlock();
            if(cache) {cache->call(state==KeepCurrent?8:6);cache->call(3);}
            for(auto *c:all) {c->call(state==KeepCurrent?8:6);c->call(3);}
            lock.lock();
            if(state==NonVolatile)for(auto *c:caches)c->call(5);
        }
        lock.unlock();
        return old==kIOMemoryPurgeableNonVolatile?NonVolatile:old==kIOMemoryPurgeableVolatile?Volatile:Empty;
    }
};
inline void IOSurfaceDeviceCache::release()
{
    IOSurface *const s=surface;
    s->retain();
    s->lock.lock();
    if(!--references_) {
        call(4);
        s->caches.remove(this);
        if(s->current==this)s->current=nullptr;
        s->release();
        delete this;
    }
    s->lock.unlock();
    s->release();
}

/* What GpuSurfaceCache.cpp links with. */
class IOSurfaceSharedEvent {public: std::atomic<uint64_t> value=0;};
IOSurfaceDeviceCache *cacheOf(OSObject *,void *,unsigned,unsigned) __asm("__ZN9IOSurface25deviceCacheForAcceleratorEPvjj");
void cacheSetControl(IOSurfaceDeviceCache *,void *,DeviceCacheControl) __asm("__ZN20IOSurfaceDeviceCache14setControlFuncEPvPFvS0_PS_jyyE");
int cacheSetCurrent(IOSurfaceDeviceCache *) __asm("__ZN20IOSurfaceDeviceCache10setCurrentEv");
void cacheMemoryValid(IOSurfaceDeviceCache *,bool) __asm("__ZN20IOSurfaceDeviceCache20processorDataUpdatedEb");
void eventSignal(IOSurfaceSharedEvent *,uint64_t) __asm("__ZN20IOSurfaceSharedEvent15signalCompletedEy");
IOSurfaceDeviceCache *cacheOf(OSObject *s,void *accelerator,unsigned buffer,unsigned plane)
{
    return static_cast<IOSurface *>(s)->findDeviceCache(accelerator,buffer,plane);
}
void cacheSetControl(IOSurfaceDeviceCache *cache,void *context,DeviceCacheControl f) {cache->setControlFunc(context,f);}
int cacheSetCurrent(IOSurfaceDeviceCache *cache)
{
    IOSurface &s=*cache->surface;
    s.lock.lock();s.current=cache;s.memory_valid=false;s.lock.unlock();
    return 0;
}
void cacheMemoryValid(IOSurfaceDeviceCache *cache,bool)
{
    IOSurface &s=*cache->surface;
    s.lock.lock();s.memory_valid=true;s.lock.unlock();
}
void eventSignal(IOSurfaceSharedEvent *event,uint64_t value) {event->value=value;}
#endif
