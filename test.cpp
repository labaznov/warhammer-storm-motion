#include <cassert>
#include "shape.hpp"
#include "motion.hpp"
int main(){
    // Demoscene §2. Nineteen weighted contacts and five individually phased tracks.
    for(int i=0;i<19;++i){
        double t=3.38+.34*i;
        Motion impact(t+.069,0),push(t+.199,0);
        V d=push.ankle[i%2]-impact.ankle[i%2];
        assert(d.x*d.x+d.z*d.z<.008*.008);
        assert(impact.strike(i%2)>=0.);
    }
    for(int id=0;id<5;++id){
        double height=0.;
        for(int frame=0;frame<87;++frame){
            Motion runner(6.78+frame/120.,id);
            height=max(height,runner.ankle[0].y);
            assert(isfinite(runner.hand[0].o.z));
        }
        assert(height>.402);
    }
    // Storm 2 §2. The hand path closes smoothly on both sides of the splice.
    Arc glove(10);
    V a=glove(cos(-.001),sin(-.001));
    V b=glove(cos(.001),sin(.001));
    assert(len(a-b)<.002);
    Motion run(7.43,0);
    assert(len(run.ankle[0]-run.ankle[1])>.13);
}
