#include <iostream>
#include "shape.hpp"
#include "motion.hpp"

int main(){
    std::cout << "seconds,hip_y,right_ankle_y,right_ankle_z,left_wrist_z\n";
    for(int frame=0;frame<83;frame++){
        double t=3.38+frame/120.;
        Motion runner(t,0);
        std::cout << t << ',' << runner.pelvis.o.y << ',' << runner.ankle[0].y
                  << ',' << runner.ankle[0].z << ',' << runner.hand[1].o.z << '\n';
    }
}
