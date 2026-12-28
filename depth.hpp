#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
using namespace std;
struct Vec { double x=0,y=0,z=0; };
Vec operator+(Vec a,Vec b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
Vec operator-(Vec a,Vec b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
Vec operator*(Vec a,double t){return {a.x*t,a.y*t,a.z*t};}
Vec operator/(Vec a,double t){return a*(1/t);}
double dot(Vec a,Vec b){return a.x*b.x+a.y*b.y+a.z*b.z;}
Vec cross(Vec a,Vec b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
Vec unit(Vec a){double n=sqrt(dot(a,a));return n>1e-12?a/n:Vec{0,0,1};}
struct Depth { int h,w; vector<double> value; };
struct Mesh {vector<Vec> p,n; vector<array<int,3>> f;};
Depth readDepth(const string& path){
    ifstream in(path,ios::binary|ios::ate);
    if(!in) throw runtime_error("Cannot open depth map: "+path);
    auto size=in.tellg(); in.seekg(0);
    double h,w; in.read((char*)&h,8); in.read((char*)&w,8);
    if(!in||!isfinite(h)||!isfinite(w)||h!=floor(h)||w!=floor(w)
        ||h<2||w<2||h>20000||w>20000||h*w>5e7
        ||size!=streamoff(16+8*h*w)) throw runtime_error("Invalid depth header/size");
    Depth d{int(h),int(w),vector<double>(size_t(h*w))};
    in.read((char*)d.value.data(),streamsize(8*d.value.size()));
    if(!in) throw runtime_error("Incomplete depth map");
    return d;
}
Mesh triangulate(const Depth& d,double xy=1,double zs=1){
    Mesh m; vector<int> idx(d.value.size(),-1);
    for(int y=0;y<d.h;y++) for(int x=0;x<d.w;x++){
        int k=y*d.w+x; double z=d.value[k]; if(!isfinite(z)||z==0) continue;
        idx[k]=int(m.p.size()); m.p.push_back({x*xy,-y*xy,-z*zs});
    }
    auto face=[&](int a,int b,int c){if(a>=0&&b>=0&&c>=0)m.f.push_back({a,b,c});};
    for(int y=0;y<d.h-1;y++) for(int x=0;x<d.w-1;x++){
        int k=y*d.w+x; int a=idx[k],b=idx[k+1],c=idx[k+d.w],e=idx[k+d.w+1];
        if(a>=0&&b>=0&&c>=0&&e>=0){face(a,c,b);face(b,c,e);}
        else {vector<int> v; for(int i:{a,c,e,b})if(i>=0)v.push_back(i);
              if(v.size()==3)face(v[0],v[1],v[2]);}
    }
    if(m.f.empty())throw runtime_error("No valid triangles");
    m.n.resize(m.p.size());
    for(auto f:m.f){Vec n=cross(m.p[f[1]]-m.p[f[0]],m.p[f[2]]-m.p[f[0]]);
        for(int i:f)m.n[i]=m.n[i]+n;}
    for(auto& n:m.n)n=unit(n);
    return m;
}
void writeMesh(const Mesh& m,const string& name,const string& format){
    ofstream out(name);if(!out)throw runtime_error("Cannot write: "+name);
    out<<fixed<<setprecision(6);
    if(format=="stl"){
        out<<"solid depth_map\n";
        for(auto f:m.f){Vec n=unit(cross(m.p[f[1]]-m.p[f[0]],m.p[f[2]]-m.p[f[0]]));
            out<<"  facet normal "<<n.x<<' '<<n.y<<' '<<n.z<<"\n    outer loop\n";
            for(int i:f){auto p=m.p[i];out<<"      vertex "<<p.x<<' '<<p.y<<' '<<p.z<<'\n';}
            out<<"    endloop\n  endfacet\n";}
        out<<"endsolid depth_map\n";
    }else if(format=="obj"){
        for(auto p:m.p)out<<"v "<<p.x<<' '<<p.y<<' '<<p.z<<'\n';
        for(auto n:m.n)out<<"vn "<<n.x<<' '<<n.y<<' '<<n.z<<'\n';
        for(auto f:m.f){out<<"f";for(int i:f)out<<' '<<i+1<<"//"<<i+1;out<<'\n';}
    }else if(format=="ply"){
        out<<"ply\nformat ascii 1.0\nelement vertex "<<m.p.size()
           <<"\nproperty float x\nproperty float y\nproperty float z\nelement face "<<m.f.size()
           <<"\nproperty list uchar int vertex_indices\nend_header\n";
        for(auto p:m.p)out<<p.x<<' '<<p.y<<' '<<p.z<<'\n';
        for(auto f:m.f)out<<"3 "<<f[0]<<' '<<f[1]<<' '<<f[2]<<'\n';
    }else throw runtime_error("Unsupported export format");
    if(!out)throw runtime_error("Export failed");
}
struct View {Vec eye;vector<Vec> clip;};
View project(const Mesh& m,Vec pos,int w,int h){
    Vec lo=m.p[0],hi=lo;
    for(auto p:m.p){lo={min(lo.x,p.x),min(lo.y,p.y),min(lo.z,p.z)};
        hi={max(hi.x,p.x),max(hi.y,p.y),max(hi.z,p.z)};}
    Vec c=(lo+hi)*.5,v=unit(pos-c),r=unit(cross({0,1,0},v)),u=cross(v,r);
    View view{v,{}}; double ax=0,ay=0,az=0;
    for(auto p:m.p){Vec q=p-c;Vec t{dot(q,r),dot(q,u),-dot(q,v)};
        view.clip.push_back(t); ax=max(ax,abs(t.x));ay=max(ay,abs(t.y));az=max(az,abs(t.z));}
    double aspect=double(w)/h,scale=max({ax/aspect,ay,1e-8})/0.88;
    for(auto& p:view.clip)p={p.x/(scale*aspect),p.y/scale,p.z/max(az,1e-8)*.9};
    return view;
}
// BMP (24-bit RGB input, top-to-bottom rows; standard bottom-up storage).
void writeBMP(const string& path,int w,int h,const vector<unsigned char>& rgb){
    int stride=(3*w+3)&~3; uint32_t data=uint32_t(stride*h); ofstream o(path,ios::binary);
    if(!o)throw runtime_error("Cannot write BMP");
    auto n16=[&](uint16_t v){o.write((char*)&v,2);};
    auto n32=[&](uint32_t v){o.write((char*)&v,4);};
    o.write("BM",2);n32(54+data);n32(0);n32(54);n32(40);
    n32(w);n32(h);n16(1);n16(24);n32(0);n32(data);n32(2835);n32(2835);n32(0);n32(0);
    vector<char> row(stride,0);
    for(int y=h-1;y>=0;y--){for(int x=0;x<w;x++){
        size_t k=3*(size_t(y)*w+x);row[3*x]=char(rgb[k+2]);row[3*x+1]=char(rgb[k+1]);row[3*x+2]=char(rgb[k]);}
        o.write(row.data(),stride);}
    if(!o)throw runtime_error("BMP write failed");
}
unsigned char byte(double v){return (unsigned char)lround(255*clamp(v,0.0,1.0));}
