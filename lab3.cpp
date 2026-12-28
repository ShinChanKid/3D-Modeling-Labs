#include "depth.hpp"
#include <dlfcn.h>
// EGL provides an off-screen OpenGL context without a window or X server.
// Types/constants are specified explicitly to avoid development-header dependencies.
using Ptr=void*;
struct Library {
    Ptr handle;
    Library(const char* name):handle(dlopen(name,RTLD_NOW|RTLD_LOCAL)){
        if(!handle)throw runtime_error(string("Cannot load ")+name);}
    ~Library(){dlclose(handle);}
    template<class T>T get(const char* name){auto p=dlsym(handle,name);
        if(!p)throw runtime_error(string("Missing symbol ")+name);
        return reinterpret_cast<T>(p);}
};
void renderOpenGL(const Mesh& m,const string& file){
    const int w=1000,h=800; Library egl("libEGL.so.1"),gl("libGL.so.1");
    auto platform=egl.get<Ptr(*)(unsigned,Ptr,const intptr_t*)>("eglGetPlatformDisplay");
    auto init=egl.get<unsigned(*)(Ptr,int*,int*)>("eglInitialize");
    auto bind=egl.get<unsigned(*)(unsigned)>("eglBindAPI");
    auto choose=egl.get<unsigned(*)(Ptr,const int*,Ptr*,int,int*)>("eglChooseConfig");
    auto surface=egl.get<Ptr(*)(Ptr,Ptr,const int*)>("eglCreatePbufferSurface");
    auto context=egl.get<Ptr(*)(Ptr,Ptr,Ptr,const int*)>("eglCreateContext");
    auto current=egl.get<unsigned(*)(Ptr,Ptr,Ptr,Ptr)>("eglMakeCurrent");
    auto destroyC=egl.get<unsigned(*)(Ptr,Ptr)>("eglDestroyContext");
    auto destroyS=egl.get<unsigned(*)(Ptr,Ptr)>("eglDestroySurface");
    auto terminate=egl.get<unsigned(*)(Ptr)>("eglTerminate");
    Ptr d=platform(0x31DD,nullptr,nullptr); // EGL_PLATFORM_SURFACELESS_MESA
    int major,minor;if(!d||!init(d,&major,&minor)||!bind(0x30A2))
        throw runtime_error("EGL / OpenGL initialization failed");
    const int cfg[]={0x3033,1,0x3040,8,0x3024,8,0x3023,8,0x3022,8,0x3025,24,0x3038};
    Ptr c;int num;if(!choose(d,cfg,&c,1,&num)||!num)throw runtime_error("No EGL config");
    const int ps[]={0x3057,w,0x3056,h,0x3038},none[]={0x3038};
    Ptr surf=surface(d,c,ps),ctx=context(d,c,nullptr,none);
    if(!surf||!ctx||!current(d,surf,surf,ctx))throw runtime_error("No OpenGL context");
    auto vp=gl.get<void(*)(int,int,int,int)>("glViewport");
    auto clearColor=gl.get<void(*)(float,float,float,float)>("glClearColor");
    auto clear=gl.get<void(*)(unsigned)>("glClear");
    auto enable=gl.get<void(*)(unsigned)>("glEnable");
    auto begin=gl.get<void(*)(unsigned)>("glBegin");auto end=gl.get<void(*)()>("glEnd");
    auto color=gl.get<void(*)(float,float,float)>("glColor3f");
    auto vertex=gl.get<void(*)(double,double,double)>("glVertex3d");
    auto finish=gl.get<void(*)()>("glFinish");
    auto store=gl.get<void(*)(unsigned,int)>("glPixelStorei");
    auto read=gl.get<void(*)(int,int,int,int,unsigned,unsigned,void*)>("glReadPixels");
    auto version=gl.get<const unsigned char*(*)(unsigned)>("glGetString");
    auto getError=gl.get<unsigned(*)()>("glGetError");
    cout<<"OpenGL: "<<version(0x1F02)<<'\n';
    View v=project(m,{330,-380,850},w,h);Vec L=unit({-.45,.55,.80});
    vp(0,0,w,h);clearColor(.085f,.115f,.15f,1);enable(0x0B71); // GL_DEPTH_TEST
    clear(0x4000|0x0100);begin(0x0004); // GL_TRIANGLES
    for(auto f:m.f)for(int i:f){double s=.24+.76*max(0.0,dot(m.n[i],L));
        color(float(.83*s),float(.76*s),float(.63*s));
        Vec p=v.clip[i];vertex(p.x,p.y,p.z);}
    end();finish();if(getError())throw runtime_error("OpenGL drawing error");
    vector<unsigned char> data(3*w*h),top(data.size());store(0x0D05,1);
    read(0,0,w,h,0x1907,0x1401,data.data()); // GL_RGB, GL_UNSIGNED_BYTE
    for(int y=0;y<h;y++)copy_n(data.data()+3*(h-1-y)*w,3*w,top.data()+3*y*w);
    writeBMP(file,w,h,top);
    current(d,nullptr,nullptr,nullptr);destroyC(d,ctx);destroyS(d,surf);terminate(d);
}
int main(int argc,char** argv){try{
    string input=argc>1?argv[1]:"data/DepthMap_1.dat";
    string output=argc>2?argv[2]:"surface.stl";
    string image=argc>3?argv[3]:"opengl.bmp";
    Depth d=readDepth(input);Mesh m=triangulate(d);
    cout<<d.h<<" x "<<d.w<<"; vertices="<<m.p.size()<<"; faces="<<m.f.size()<<'\n';
    writeMesh(m,output,"stl");renderOpenGL(m,image);return 0;
}catch(const exception& e){cerr<<e.what()<<'\n';return 1;}}
