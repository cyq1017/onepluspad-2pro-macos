/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "SensorsGuard.h"
#include "SensorsRpc.h"
#include "SensorsHealth.h"
#include <assert.h>
#include <stdlib.h>
static uint64_t now(void *p) { (void)p; return 100; }
static void wait_ms(void *p,uint32_t ms) {(void)p;(void)ms;}
int main(void) {
    Sm8750AdspHealth h={.version=SM8750_ADSP_HEALTH_VERSION,.dsp_up=1,.fatal_reports=4};
    h.crash[0]='x';
    SgDsp healthy=sensors_dsp_of(&h);
    assert(!healthy.fatal && !healthy.crash);
    h.fatal=1; healthy=sensors_dsp_of(&h); assert(healthy.fatal);
    SgGuard g; sg_init(&g,0);
    SgDsp d={.dsp_up=1,.charger_state=SG_CHARGER_UP,.charger_ups=1,.link_generation=1};
    assert(sg_observe(&g,&d,0)==SG_RUN);
    for(unsigned i=0;i<20;i++) {sg_result(&g,0,i); assert(g.state==SG_BACKOFF);}
    for(unsigned i=0;i<4000;i++)sg_file_call(&g,1);
    assert(g.state!=SG_OFF);
    d.link_generation++; d.charger_ups++;
    assert(sg_observe(&g,&d,2)==SG_RUN); assert(!g.failures && !g.backoff_until);
    d.fatal=1; assert(sg_observe(&g,&d,3)==SG_WAIT); assert(!sg_serve_files(&g));
    d.fatal=0; d.link_generation++;
    assert(sg_observe(&g,&d,4)==SG_RUN);
    d.charger_state=0; assert(sg_observe(&g,&d,5)==SG_WAIT);
    d.charger_state=SG_CHARGER_UP; assert(sg_observe(&g,&d,6)==SG_RUN);
    sg_disable(&g); d.link_generation++;
    assert(sg_observe(&g,&d,7)==SG_OFF);
    SsrCore *c=calloc(1,sizeof(*c)); SsrConfig cfg={0};
    SsrOps ops={.now_ms=now,.wait=wait_ms};
    ssr_core_init(c,&ops,&cfg); ssr_core_abort(c,"test");
    assert(ssr_core_retry(c));
    ssr_core_abort(c,"test"); c->status.release=SSR_RELEASE_UNANSWERED;
    assert(!ssr_core_retry(c));
    ssr_core_channel(c,0); assert(ssr_core_step(c));
    assert(c->status.stage==SsrStChannel && c->status.release==SSR_RELEASE_NONE);
    free(c);
}
