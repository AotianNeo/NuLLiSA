#define COBJMACROS
#include <winsock2.h>
#include <windows.h>
#include <initguid.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <d3d11.h>
#include <dwmapi.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#define OK(x) do {HRESULT hr=(x); if(FAILED(hr)){printf("line %d HRESULT %08lx\n",__LINE__,hr);return 1;}}while(0)
static void fill(BYTE *p,UINT n){
 static unsigned phase;
 short *s=(short*)p;
 while(n--){short v=1200*sin((phase++%120)*6.283185307/120);*s++=v;*s++=v;}
}
static IAudioClient *ac;
static IAudioRenderClient *rc;
static UINT cap,low,empty;
static volatile LONG stop,consumed;
static DWORD WINAPI feed(void *arg){
 OK(CoInitializeEx(NULL,COINIT_MULTITHREADED));
 SetThreadPriority(GetCurrentThread(),THREAD_PRIORITY_HIGHEST);
 unsigned submitted=cap;
 while(!InterlockedCompareExchange(&stop,0,0)){
  UINT pad;BYTE *p;
  OK(IAudioClient_GetCurrentPadding(ac,&pad));
  InterlockedExchange(&consumed,submitted-pad);
  if(!pad)empty++;
  if(pad<low)low=pad;
  if(pad<cap){
   OK(IAudioRenderClient_GetBuffer(rc,cap-pad,&p));
   fill(p,cap-pad);submitted+=cap-pad;
   OK(IAudioRenderClient_ReleaseBuffer(rc,cap-pad,0));
  }
  Sleep(2);
 }
 CoUninitialize();
 return 0;
}
int main(void){
 MEMORYSTATUSEX memory={.dwLength=sizeof memory};GlobalMemoryStatusEx(&memory);printf("RAM %.4f GiB\n",memory.ullTotalPhys/1073741824.0);
 WSADATA ws; WSAStartup(0x202,&ws);
 SOCKET sock=socket(AF_INET,SOCK_DGRAM,0);
 struct sockaddr_in host={.sin_family=AF_INET,.sin_port=htons(8714)};
 const char *probe_host=getenv("PROBE_HOST"); host.sin_addr.s_addr=inet_addr((probe_host&&*probe_host)?probe_host:"127.0.0.1");
 OK(CoInitializeEx(NULL,COINIT_MULTITHREADED));
 IMMDeviceEnumerator *en; IMMDevice *dev; IAudioClock *clk;
 OK(CoCreateInstance(&CLSID_MMDeviceEnumerator,NULL,CLSCTX_ALL,&IID_IMMDeviceEnumerator,(void**)&en));
 OK(IMMDeviceEnumerator_GetDefaultAudioEndpoint(en,eRender,eConsole,&dev));
 OK(IMMDevice_Activate(dev,&IID_IAudioClient,CLSCTX_ALL,NULL,(void**)&ac));
 WAVEFORMATEX fmt={1,2,48000,192000,4,16,0};
 OK(IAudioClient_Initialize(ac,0,0x88000000,1000000,0,&fmt,NULL));
 OK(IAudioClient_GetService(ac,&IID_IAudioRenderClient,(void**)&rc));
 OK(IAudioClient_GetService(ac,&IID_IAudioClock,(void**)&clk));
 UINT64 af; REFERENCE_TIME period,min,lat;
 OK(IAudioClock_GetFrequency(clk,&af)); OK(IAudioClient_GetBufferSize(ac,&cap));
 OK(IAudioClient_GetDevicePeriod(ac,&period,&min)); OK(IAudioClient_GetStreamLatency(ac,&lat));
 printf("period=%lld min=%lld latency=%lld (100ns) frames=%u af=%llu\n",period,min,lat,cap,af);
 HWND w=CreateWindowA("STATIC","AV sync",WS_VISIBLE|WS_OVERLAPPEDWINDOW,80,80,640,360,NULL,NULL,NULL,NULL);
 DXGI_SWAP_CHAIN_DESC d={0}; d.BufferDesc.Format=DXGI_FORMAT_R8G8B8A8_UNORM;d.SampleDesc.Count=1;
 d.BufferUsage=DXGI_USAGE_RENDER_TARGET_OUTPUT;d.BufferCount=2;d.OutputWindow=w;d.Windowed=1;d.SwapEffect=DXGI_SWAP_EFFECT_FLIP_SEQUENTIAL;
 IDXGISwapChain *sc; ID3D11Device *gpu; ID3D11DeviceContext *ctx;
 OK(D3D11CreateDeviceAndSwapChain(NULL,D3D_DRIVER_TYPE_HARDWARE,NULL,0,NULL,0,D3D11_SDK_VERSION,&d,&sc,&gpu,NULL,&ctx));
 BYTE *p; OK(IAudioRenderClient_GetBuffer(rc,cap,&p));fill(p,cap);OK(IAudioRenderClient_ReleaseBuffer(rc,cap,0));
 LARGE_INTEGER f,q; QueryPerformanceFrequency(&f);
 low=cap;
 OK(IAudioClient_Start(ac));
 HANDLE pump=CreateThread(NULL,0,feed,NULL,0,NULL);
 if(!pump)return 1;
 double sx=0,sy=0,sxx=0,sxy=0;
 unsigned warm=0;LONG base=0; UINT64 stamp=0;
 unsigned frames=0,back=0; UINT64 start=0,a0=0,prev=0,u0=0,t0=0,last=0;
 double sec=0,jitter=0,step=0; DWM_TIMING_INFO first={0};
 for(;;){
  MSG msg;while(PeekMessage(&msg,NULL,0,0,PM_REMOVE))DispatchMessage(&msg);
  OK(IDXGISwapChain_Present(sc,1,0));
  if(warm++<600)continue;
  DWM_TIMING_INFO dt={.cbSize=sizeof dt};OK(DwmGetCompositionTimingInfo(NULL,&dt));
  UINT64 a,aq,u,t;OK(IAudioClock_GetPosition(clk,&a,&aq));QueryUnbiasedInterruptTime(&u);t=GetTickCount64();QueryPerformanceCounter(&q);
  if(!start){if(a==0 && ++frames<120)continue;base=InterlockedCompareExchange(&consumed,0,0);stamp=aq;frames=0;start=last=q.QuadPart;a0=prev=a;u0=u;t0=t;first=dt;}
  sec=(q.QuadPart-start)/(double)f.QuadPart;
  if(a<prev)back++;
  double delta=((double)a-prev)/af;step=fmax(step,delta);jitter=fmax(jitter,fabs(delta-(q.QuadPart-last)/(double)f.QuadPart));prev=a;last=q.QuadPart;
  double elapsed=(a-a0)/(double)af;
  sx+=sec;sy+=elapsed;sxx+=sec*sec;sxy+=sec*elapsed;
  if(!(frames%120)||sec>=10)
   printf("SAMPLE qpc=%.6f pos=%.6f aq=%.6f dequeued=%.6f\n",sec,elapsed,(aq-stamp)/1e7,(InterlockedCompareExchange(&consumed,0,0)-base)/48000.0);
  if(!(frames%12)||sec>=10)sendto(sock,(char*)&sec,sizeof sec,0,(void*)&host,sizeof host);
  if(sec>=10){
   InterlockedExchange(&stop,1);
   WaitForSingleObject(pump,INFINITE);
   DWORD err;GetExitCodeThread(pump,&err);if(err)return 1;
   double count=frames+1;
   printf("audio_fit_ppm=%.3f warmup=600\n",1e6*((count*sxy-sx*sy)/(count*sxx-sx*sx)-1));
   double audio=(a-a0)/(double)af,unbiased=(u-u0)/1e7,tick=(t-t0)/1e3,vblank=(dt.qpcVBlank-first.qpcVBlank)/(double)f.QuadPart;
   printf("qpc=%.7f audio=%.7f unbiased=%.7f tick=%.7f vblank=%.7f ppm_vs_qpc=%.2f/%.2f/%.2f/%.2f\n",sec,audio,unbiased,tick,vblank,1e6*(audio/sec-1),1e6*(unbiased/sec-1),1e6*(tick/sec-1),1e6*(vblank/sec-1));
   printf("frames=%u refresh=%llu missed=%llu dropped=%llu empty=%u minpad=%u back=%u maxstep_ms=%.3f maxjitter_ms=%.3f\n",frames,dt.cRefresh-first.cRefresh,dt.cFramesMissed-first.cFramesMissed,dt.cFramesDropped-first.cFramesDropped,empty,low,back,step*1000,jitter*1000);break;
  }
  frames++;
 }
 IAudioClient_Stop(ac);return 0;
}
