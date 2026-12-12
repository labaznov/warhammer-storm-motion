#pragma once

// Cyclic cubic sampling of a recorded run. All positions are in metres.
#include "stride.hpp"
struct Take {
    int index;
    double f;
    Take(double phase):index(int(90*phase)),f(90*phase-index){}
    V operator()(int bone)const{
        auto point=[&](int offset){return capture[(index+offset+90)%90][bone];};
        V a=point(-1),b=point(0),c=point(1),d=point(2);
        return mix(b,c,f*f*(3.-2.*f))+(c-a)*(.5*f*(1.-f)*(1.-f))+(b-d)*(.5*f*f*(1.-f));
    }
};

// Two harmonics of the original shoulder, elbow and glove trajectories.
// The same cyclic fit is used on both sides of the splice in the take.
struct Arc {
    V center,cosine[2],sine[2];
    explicit Arc(int bone){
        for(int i=0;i<90;i++){
            V p=capture[i][bone]*(1./90.);
            center=center+p;
            for(int j=0;j<2;j++){
                double angle=tau*(j+1)*i/90.;
                cosine[j]=cosine[j]+p*(2.*cos(angle));
                sine[j]=sine[j]+p*(2.*sin(angle));
            }
        }
    }
    V operator()(double c,double s)const{
        return center+cosine[0]*c+sine[0]*s+(cosine[1]*(c*c-s*s)+sine[1]*(2.*c*s))*.71;
    }
};

// Time scale, phase offset in cycles and formation coordinates in metres.
struct Pace {
    double tempo,offset,lane,depth;
};

// Retain the full precision of the original phase stagger, including 3 * .3617.
constexpr Pace formation[]={
    {1.,    0.,                 0.,   0.},
    {1.029, .3617,              1.21, .92},
    {.964,  .7234,             -1.23, 1.27},
    {1.016, 1.0851000000000002, 2.52, 1.81},
    {.983,  1.4468,            -2.62, 2.36},
};

// A world-space pose sampled at an absolute time, facing positive Z.
struct Motion {
    double t,phase,beat,sway,run,lift,cycle;
    int id;
    F pelvis,body,face,hand[2];
    V ankle[2],boot[2],elbow[2],shoulder[2],knee[2];
    Motion(double time,int who):t(time),id(who){
        double start=smooth(2.42,3.54,t),still=1.-start;
        double hold=smooth(9.74,10.45,t)-smooth(12.13,13.07,t);
        const Pace& pace=formation[id];
        double stride=2.0/pace.tempo;
        double clock=(t-3.38)/.68-max(0.,t-9.78)*.744+max(0.,t-12.25)*.36;
        cycle=1./(pace.tempo*(1./.68-(t>=9.78?.744:0.)+(t>=12.25?.36:0.)));
        phase=frac(clock*pace.tempo+pace.offset);
        beat=cos(tau*phase);sway=sin(tau*phase);
        run=start*(1.-.39*hold);
        Take take(phase);
        double progress=2.*clock-14.4;
        if(t<3.25)progress=-16.95+.297*t+.24*pow(max(0.,t-2.37),2.);
        bool front=t<6.75||(t>=9.75&&t<12.25);
        double lane=pace.lane*(front?1.06:1.);
        double delay=pace.depth*(front?-1.03:1.);
        double shock=exp(-pow((t-4.81)*5.,2.))+.77*exp(-pow((t-6.06)*5.,2.));
        double height=mix(.926+.006*sin(3.2*t),take(0).y+.009,start)-.043*shock;
        V root{lane+(take(0).x+.007)*1.48*start+.015*sin(2*t+id),height,progress+delay};
        V hips=take(11)-take(3),chest=take(15)-take(7);
        pelvis=F{root}.ry(-atan2(hips.z,hips.x)*start).rz(atan2(hips.y,hips.x)*start);
        double glance=smooth(.42,2.43,t);
        double turn=-atan2(chest.z,chest.x);
        double lean=atan2(take(1).z,take(1).y);
        body=F{root}.ry(turn*start-.161*still+.041*sin(2.4*t+id))
            .rx(.081+lean*run*.53+.082*shock+.024*sin(t*3.1)).rz(atan2(chest.y,chest.x)*start);
        face=body.at({take(2).x*.48*start,.723,.049}).ry(-.047*sin(t*4.1+id)-.72*turn*start+still*(.345-.098*glance))
            .rx(-.116*start+(.162-.092*glance)*still-.104*hold-.041*shock+.024*sin(t*5.2)).rz(-.04*sway*start-.044*still);
        lift=smooth(10.03,12.19,t)*(1.-smooth(13.45,14.93,t));
        double charge=smooth(12.94,14.4,t);
        for(int i=0;i<2;i++){
            int b=3+i*8;
            double k=2*i-1;
            double u=frac(phase+.5*i);
            V heel=take(b+2),tip=take(b+3)-heel;
            // Keep the loaded boot fixed in world coordinates through stance.
            // Roll onto the toe, then recover the ankle along the measured arc.
            double contact=1.-smooth(.313,.504,u)+smooth(.884,1.,u);
            double off=(.14-u+(u>.72?1.:0.))*stride;
            double angle=clamp(atan2(-tip.y,tip.z)-.295,-.19,1.57)*(1.-contact);
            double rise=max(0.,heel.y+take(0).y-.083)*.953;
            double sole=.105*cos(angle)+max(.212*sin(angle),-.095*sin(angle));
            double y=max(sole,.105+rise*(1.-contact));
            V moving=root+V{.70*heel.x+.108*k,y-height,heel.z*.849};
            ankle[i]=mix(moving,V{lane+.147*k,y,progress+delay+off},contact);
            boot[i]={angle,u,rise};
            V hip=pelvis({k*.157,0,0});
            // Roll forward through the ball. A smooth reach envelope keeps a
            // few degrees of knee flexion even on the longest follow-through.
            V diff=hip-ankle[i];
            double required=hip.y-sqrt(max(.0,.901*.901-diff.x*diff.x-diff.z*diff.z));
            double excess=required-ankle[i].y;
            double shift=.5*(excess+sqrt(excess*excess+.000033));
            ankle[i].y+=shift;
            boot[i].x+=shift*4.74;
            V pole=take(b+1)-take(b);
            knee[i]=bend(hip,ankle[i],pole+V{.059*k,0,.041},.453,.454);
            shoulder[i]=body({k*.296,.463,.016});
            // The gauntlet hangs from the torso until the runner pushes off.
            static const Arc arcs[][3]={{Arc(7),Arc(8),Arc(10)},{Arc(15),Arc(16),Arc(18)}};
            V joint=arcs[i][1](beat,sway),grip=arcs[i][2](beat,sway);
            V upper=unit(joint-arcs[i][0](beat,sway)+V{k*.048,0,.004});
            V lower=unit(grip-joint+V{-.013*k,.035,.012});
            V swingpath=upper*.324+lower*.31;
            swingpath.x=k*(.098+.033*tanh((k*swingpath.x-.074)*8.));
            V rest=body({k*.397,-.024,.162});
            V palm=mix(rest,shoulder[i]+mix(V{k*.096,-.283,.182},swingpath,.818),start);
            double swing=tanh((grip.z-.12)*4.)*start;
            if(!id&&i==0){
                double movement=smooth(9.72,10.66,t)*(1.-smooth(14.24,15.2,t));
                V target=body({-.373-.309*lift,.219+.735*lift-.019*charge,.372+.062*sin(pi*lift)-.263*lift+.024*charge});
                double carry=smooth(3.13,3.54,t);
                palm=mix(body({-.377,.014+.11*carry+.043*swing*carry,.24+.171*carry+.052*swing}),target,movement);
            }
            if(id==1&&i==1)palm=body({.446,.321+.032*swing,.317});
            bool loaded=(!id&&i==0)||(id==1&&i==1);
            V polearm=mix(body.dir({k*.36,-.67,-.94}),upper+V{.14*k,-.05,-.09},start);
            V axis=loaded?body.dir({k*.49,-.86,-1.}):polearm;
            lower=mix(body.dir({-.08*k,-.44,.896}),lower,start);
            elbow[i]=bend(shoulder[i],palm,axis,.324,.31);
            hand[i]=F{palm}.ry(-k*.21).rx(.06+(.013+.022*start)*sin(t*6+id)-(loaded?.125*lift:.32*lower.y));
            if(!loaded){
                double unloaded=clamp(.19+.28*lower.z,.06,.47);
                hand[i]=hand[i].rz(k*unloaded).rx(-.14*lower.z).ry(k*.41);
            }
            if(id==1&&i==1)hand[i]=hand[i].rz(-.050*sin(4*t)+.134).rx(-.183);
        }
    }

    double strike(int i)const{
        double age=boot[i].y*cycle;
        return (age<.256 && t>3.25)?age:-1.;
    }
};
