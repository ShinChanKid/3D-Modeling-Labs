#include "depth.hpp"
#include "config.hpp"
#include <filesystem>
struct Material {
    string model;double ambient,kd,ks,shine,rough,f0;Vec color;
};
double positive(double x){return max(0.0,x);}
Vec shade(Vec N,Vec L,Vec V,const Material& m,double intensity){
    double nl=positive(dot(N,L)),nv=positive(dot(N,V));
    Vec ambient=m.color*m.ambient;
    if(nl<=0||nv<=0)return ambient;
    if(m.model=="lambert")return ambient+m.color*(m.kd*nl*intensity);
    if(m.model=="phong"){
        Vec R=N*(2*nl)-L;
        double sp=m.ks*pow(positive(dot(R,V)),m.shine);
        return ambient+(m.color*(m.kd*nl)+Vec{sp,sp,sp})*intensity;
    }
    // Cook-Torrance: GGX distribution, Schlick-GGX masking, Schlick Fresnel.
    Vec H=unit(L+V);double nh=positive(dot(N,H)),vh=positive(dot(V,H));
    double a=m.rough*m.rough,a2=a*a,den=nh*nh*(a2-1)+1;
    double D=a2/(3.141592653589793*den*den);
    double k=(m.rough+1)*(m.rough+1)/8;
    auto G1=[k](double x){return x/(x*(1-k)+k);};
    double G=G1(nl)*G1(nv),F=m.f0+(1-m.f0)*pow(1-vh,5);
    double sp=m.ks*D*G*F/max(4*nl*nv,1e-8);
    return ambient+(m.color*(m.kd*(1-F))+Vec{sp,sp,sp})*(nl*intensity);
}
vector<unsigned char> render(const Mesh& mesh,Vec camera,Vec L,
                             double intensity,const Material& mat,int w,int h){
    View view=project(mesh,camera,w,h);
    for(auto& p:view.clip){p.x=(p.x+1)*w/2;p.y=(1-p.y)*h/2;}
    vector<double> depth(size_t(w)*h,numeric_limits<double>::infinity());
    vector<unsigned char> rgb(3*size_t(w)*h);
    for(size_t i=0;i<depth.size();i++){rgb[3*i]=22;rgb[3*i+1]=29;rgb[3*i+2]=38;}
    auto edge=[](Vec a,Vec b,Vec p){return (b.x-a.x)*(p.y-a.y)-(b.y-a.y)*(p.x-a.x);};
    for(auto f:mesh.f){
        Vec a=view.clip[f[0]],b=view.clip[f[1]],c=view.clip[f[2]];
        double area=edge(a,b,c);if(abs(area)<1e-10)continue;
        int x0=max(0,int(floor(min({a.x,b.x,c.x}))));
        int x1=min(w-1,int(ceil(max({a.x,b.x,c.x}))));
        int y0=max(0,int(floor(min({a.y,b.y,c.y}))));
        int y1=min(h-1,int(ceil(max({a.y,b.y,c.y}))));
        for(int y=y0;y<=y1;y++)for(int x=x0;x<=x1;x++){
            Vec p{x+.5,y+.5,0};
            double u=edge(b,c,p)/area,v=edge(c,a,p)/area,t=1-u-v;
            if(min({u,v,t})<-1e-9)continue;
            double z=u*a.z+v*b.z+t*c.z;size_t i=size_t(y)*w+x;
            if(z>=depth[i])continue;
            depth[i]=z;
            Vec N=unit(mesh.n[f[0]]*u+mesh.n[f[1]]*v+mesh.n[f[2]]*t);
            Vec col=shade(N,L,view.eye,mat,intensity);
            rgb[3*i]=::byte(col.x);rgb[3*i+1]=::byte(col.y);rgb[3*i+2]=::byte(col.z);
        }
    }
    return rgb;
}
int main(int argc,char** argv){try{
    if(argc!=2)throw runtime_error("Usage: lab4 config.json");
    J root=readJSON(argv[1]);
    const J &in=root.get("input"),&out=root.get("output"),
        &r=root.get("reflection_model"),&light=root.get("light"),
        &cam=root.get("camera");
    string source=in.get("file_name").asString(),meshFile=out.get("file_name").asString(),
        fmt=out.get("format").asString(),image=out.get("image").asString();
    double xy=in.get("xy_scale").asNumber(),zs=in.get("depth_scale").asNumber();
    double dw=out.get("width").asNumber(),dh=out.get("height").asNumber();
    if(dw<64||dw>4096||dh<64||dh>4096||floor(dw)!=dw||floor(dh)!=dh||xy<=0||zs<=0)
        throw runtime_error("Invalid dimensions or scale");
    int w=int(dw),h=int(dh);
    Material mat{r.get("name").asString(),r.get("ambient").asNumber(),
        r.get("diffuse").asNumber(),r.get("specular").asNumber(),
        r.get("shininess").asNumber(),r.get("roughness").asNumber(),
        r.get("f0").asNumber(),r.get("color").asVec()};
    if(mat.model!="lambert"&&mat.model!="phong"&&mat.model!="cook_torrance")
        throw runtime_error("Unknown reflection model");
    if(mat.rough<=0||mat.rough>1||mat.f0<0||mat.f0>1||mat.shine<=0||
       mat.ambient<0||mat.kd<0||mat.ks<0)
        throw runtime_error("Invalid material");
    Vec L=light.get("direction").asVec(),camera=cam.get("position").asVec();
    double intensity=light.get("intensity").asNumber();
    if(dot(L,L)<1e-12||intensity<0)throw runtime_error("Invalid light");
    Mesh m=triangulate(readDepth(source),xy,zs);
    for(const string& path:{meshFile,image}){
        auto parent=filesystem::path(path).parent_path();
        if(!parent.empty())filesystem::create_directories(parent);
    }
    writeMesh(m,meshFile,fmt);writeBMP(image,w,h,render(m,camera,unit(L),intensity,mat,w,h));
    cout<<mat.model<<"; "<<fmt<<"; vertices="<<m.p.size()<<"; faces="<<m.f.size()
        <<"; BMP "<<w<<" x "<<h<<'\n';
    return 0;
}catch(const exception& e){cerr<<e.what()<<'\n';return 1;}}
