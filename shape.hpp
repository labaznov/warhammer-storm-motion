#pragma once
#include <cmath>
#include <vector>
#include <algorithm>
#include <random>
#include <array>
using namespace std;
constexpr double pi=3.141592653589793, tau=2*pi;
double sat(double x){return clamp(x,0.,1.);}
double mix(double a,double b,double t){return a+(b-a)*t;}
double smooth(double a,double b,double v){double u=sat((v-a)/(b-a));return u*u*(3-2*u);}
double frac(double a){return a-floor(a);}

// Position, direction or linear reflectance.
struct V{
    double x,y,z;
    V(double x=0,double y=0,double z=0):x(x),y(y),z(z){}
    V operator+(V a)const{return {x+a.x,y+a.y,z+a.z};}
    V operator-(V a)const{return {x-a.x,y-a.y,z-a.z};}
    V operator*(double k)const{return {x*k,y*k,z*k};}
    V operator*(V k)const{return {x*k.x,y*k.y,z*k.z};}
};
V X{1,0,0},Y{0,1,0},Z{0,0,1};
double dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
V cross(V a,V b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
double len(V a){return sqrt(dot(a,a));}
V unit(V a){return a*(1./max(1e-10,len(a)));}
V mix(V a,V b,double t){return a+(b-a)*t;}

// Orthonormal frame for nested pieces, following study 530.
struct F{
    V o,x=X,y=Y,z=Z;
    V dir(V p)const{return x*p.x+y*p.y+z*p.z;}
    V operator()(V p)const{return o+dir(p);}
    F at(V p)const{return {o+dir(p),x,y,z};}
    F rx(double a)const{return {o,x,y*cos(a)+z*sin(a),z*cos(a)-y*sin(a)};}
    F ry(double a)const{return {o,x*cos(a)-z*sin(a),y,z*cos(a)+x*sin(a)};}
    F rz(double a)const{return {o,x*cos(a)+y*sin(a),y*cos(a)-x*sin(a),z};}
};
F upright(V a,V b,V side=X){
    auto y=unit(b-a),z=unit(cross(side,y));
    return {a,cross(y,z),y,z};
}
F forward(V a,V b){auto z=unit(b-a),x=unit(cross(Y,z));return {a,x,cross(z,x),z};}
V bend(V a,V b,V pole,double l,double m){
    V n=unit(b-a);
    double k=(l*l-m*m+dot(b-a,b-a))/(2*len(b-a));
    return a+n*k+unit(pole-n*dot(n,pole))*sqrt(max(0.,l*l-k*k));
}
