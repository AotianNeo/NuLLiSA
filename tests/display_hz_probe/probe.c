#define COBJMACROS
#define _WIN32_WINNT 0x0a00
#include <windows.h>
#include <d3d11.h>
#include <dwmapi.h>
#include <stdio.h>
#include <mmsystem.h>
#include <stdlib.h>

#define CHECK(call) do { HRESULT hr_ = (call); if (FAILED(hr_)) { \
    printf("%s failed %08lx\n", #call, (unsigned long)hr_); exit(2); } } while (0)

static double freq;
static LONGLONG now(void) {
    LARGE_INTEGER t;
    QueryPerformanceCounter(&t);
    return t.QuadPart;
}

static void display(void) {
    int lx = GetSystemMetrics(SM_CXSCREEN), ly = GetSystemMetrics(SM_CYSCREEN);
    if (!SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2))
        printf("DPI awareness error %lu\n", GetLastError());
    HMONITOR mon = MonitorFromPoint((POINT){0,0}, MONITOR_DEFAULTTOPRIMARY);
    HMODULE sh = LoadLibraryW(L"Shcore.dll");
    if (!sh) exit(3);
    typedef HRESULT (WINAPI *MonitorDpi)(HMONITOR,int,UINT*,UINT*);
    MonitorDpi get = (MonitorDpi)GetProcAddress(sh,"GetDpiForMonitor");
    if (!get) exit(3);
    UINT x,y;
    CHECK(get(mon,0,&x,&y));
    printf("logical=%dx%d aware=%dx%d systemDpi=%u monitor=%ux%u scale=%.1f%%\n",
        lx,ly,GetSystemMetrics(SM_CXSCREEN),GetSystemMetrics(SM_CYSCREEN),
        GetDpiForSystem(),x,y,x*100./96);
    FreeLibrary(sh);
    DEVMODEW m = {.dmSize=sizeof(m)};
    if (!EnumDisplaySettingsExW(NULL,ENUM_CURRENT_SETTINGS,&m,0)) exit(4);
    printf("active=%lux%lu %lubpp %luHz\n",m.dmPelsWidth,m.dmPelsHeight,m.dmBitsPerPel,m.dmDisplayFrequency);
    if (EnumDisplaySettingsExW(NULL,ENUM_REGISTRY_SETTINGS,&m,0))
        printf("registry=%lux%lu %luHz\n",m.dmPelsWidth,m.dmPelsHeight,m.dmDisplayFrequency);
    for (int raw=0;raw<=1;raw++) {
        DWORD rates[1024], nr=0,i;
        for (i=0;EnumDisplaySettingsExW(NULL,i,&m,raw?EDS_RAWMODE:0);i++) {
            DWORD j=0;
            while (j<nr && rates[j]!=m.dmDisplayFrequency) j++;
            if (j==nr) {
                if (nr==1024) exit(5);
                rates[nr++]=m.dmDisplayFrequency;
            }
        }
        printf("raw=%d modes=%lu Hz:",raw,i);
        for (DWORD j=0;j<nr;j++) printf(" %lu",rates[j]);
        puts("");
    }
}

static DWM_TIMING_INFO timing(void) {
    DWM_TIMING_INFO t={.cbSize=sizeof(t)};
    CHECK(DwmGetCompositionTimingInfo(NULL,&t));
    return t;
}

static int compare(const void *a,const void *b) {
    double x=*(const double *)a,y=*(const double *)b;
    return (x>y)-(x<y);
}

static int bench(IDXGISwapChain *sc,ID3D11DeviceContext *ctx,ID3D11RenderTargetView *rt,UINT sync) {
    static double ms[300000];
    unsigned n=0;
    SYSTEMTIME utc;
    GetSystemTime(&utc);
    LONGLONG start=now(),last=start;
    do {
        MSG msg;
        while (PeekMessageW(&msg,NULL,0,0,PM_REMOVE)) DispatchMessageW(&msg);
        float color[]={.05f,(n%128)/160.f,.55f,1.f};
        ID3D11DeviceContext_ClearRenderTargetView(ctx,rt,color);
        HRESULT hr=IDXGISwapChain_Present(sc,sync,0);
        if (hr!=S_OK) {printf("Present status %08lx\n",(unsigned long)hr);return 1;}
        LONGLONG end=now();
        if (n>=sizeof(ms)/sizeof(*ms)) exit(7);
        ms[n++]=(end-last)*1000./freq;
        last=end;
    } while (last-start<3*freq);
    qsort(ms,n,sizeof(*ms),compare);
    printf("UTC %02u:%02u:%02u.%03u Present(%u,0) n=%u seconds=%.4f fps=%.3f ms p50=%.3f p95=%.3f p99=%.3f\n",
        utc.wHour,utc.wMinute,utc.wSecond,utc.wMilliseconds,sync,n,(last-start)/freq,n*freq/(last-start),
        ms[(50*n-1)/100],ms[(95*n-1)/100],ms[(99*n-1)/100]);
    return 0;
}

// Fixed-width gdi32 thunk structures from d3dkmthk.h.
typedef struct { HDC dc; UINT adapter; LUID luid; UINT source; } OpenDC;
typedef struct { UINT adapter,device,source; } WaitVB;
typedef LONG (WINAPI *Thunk)(void *);
typedef LONG (WINAPI *Resolution)(ULONG*,ULONG*,ULONG*);

static void resolution(void) {
    Resolution query=(Resolution)GetProcAddress(GetModuleHandleW(L"ntdll"),"NtQueryTimerResolution");
    ULONG low,high,current;
    if (query && !query(&low,&high,&current))
        printf("NtQueryTimerResolution min=%lu max=%lu current=%lu (100ns)\n",low,high,current);
}

static void diagnostics(IDXGIAdapter *adapter) {
    HMODULE g=GetModuleHandleW(L"gdi32");
    Thunk open=(Thunk)GetProcAddress(g,"D3DKMTOpenAdapterFromHdc");
    Thunk wait=(Thunk)GetProcAddress(g,"D3DKMTWaitForVerticalBlankEvent");
    Thunk closeAdapter=(Thunk)GetProcAddress(g,"D3DKMTCloseAdapter");
    OpenDC dc={.dc=GetDC(NULL)};
    int ok=open && wait && closeAdapter && !open(&dc);
    WaitVB vb={dc.adapter,0,dc.source};
    IDXGIOutput *out;
    CHECK(IDXGIAdapter_EnumOutputs(adapter,0,&out));
    HANDLE timer=CreateWaitableTimerExW(NULL,NULL,2,TIMER_ALL_ACCESS);
    const char *names[]={"Sleep1","Sleep1-period1","Timer1","Timer8.333","D3DKMTWaitForVerticalBlankEvent","DwmFlush","WaitForVBlank"};
    resolution();
    int period=0;
    for (int k=0;k<7;k++) {
        if (k==1) { period=timeBeginPeriod(1)==0; printf("period1=%d\n",period); resolution(); }
        if (k==4 && period) { timeEndPeriod(1); resolution(); }
        double ms[120];
        LONGLONG start=now(),last=start;
        int n;
        for (n=0;n<120;n++) {
            LARGE_INTEGER due={.QuadPart=k==2?-10000:-83333};
            if (k<2) Sleep(1);
            else if (k<4) {
                if (!timer || !SetWaitableTimer(timer,&due,0,NULL,NULL,FALSE) ||
                    WaitForSingleObject(timer,1000)!=WAIT_OBJECT_0) break;
            } else if (k==4) { if (!ok || wait(&vb)) break; }
            else if (k==5) { if (FAILED(DwmFlush())) break; }
            else if (FAILED(IDXGIOutput_WaitForVBlank(out))) break;
            LONGLONG end=now();
            ms[n]=(end-last)*1000./freq;
            last=end;
        }
        if (n!=120) { printf("%s failed n=%d\n",names[k],n); continue; }
        qsort(ms,n,sizeof(*ms),compare);
        printf("%s Hz=%.3f ms p50=%.3f p95=%.3f p99=%.3f\n",
               names[k],n*freq/(last-start),ms[59],ms[113],ms[118]);
    }
    if (ok) closeAdapter(&dc.adapter);
    ReleaseDC(NULL,dc.dc);
    if (timer) CloseHandle(timer);
    IDXGIOutput_Release(out);
}

int main(int argc,char **argv) {
    setbuf(stdout,NULL);
    LARGE_INTEGER f;
    QueryPerformanceFrequency(&f);
    freq=(double)f.QuadPart;
    display();
    if (argc>1 && !strcmp(argv[1],"info")) return 0;
    DWM_TIMING_INFO a=timing();
    LONGLONG start=now();
    Sleep(2000);
    DWM_TIMING_INFO b=timing();
    printf("DWM refresh=%u/%u compose=%u/%u period=%llu QPF=%lld displayed=%llu->%llu delta=%llu seconds=%.4f\n",
        b.rateRefresh.uiNumerator,b.rateRefresh.uiDenominator,b.rateCompose.uiNumerator,b.rateCompose.uiDenominator,
        (unsigned long long)b.qpcRefreshPeriod,f.QuadPart,a.cFramesDisplayed,b.cFramesDisplayed,
        b.cFramesDisplayed-a.cFramesDisplayed,(now()-start)/freq);
    int failed=0;
    for (int i=0;i<5;i++) {
        int full=i>=3, width=full?GetSystemMetrics(SM_CXSCREEN):800;
        int height=full?GetSystemMetrics(SM_CYSCREEN):600;
        HWND hwnd=CreateWindowExW(WS_EX_TOPMOST,L"STATIC",L"Wave 2C",WS_POPUP|WS_VISIBLE,
            full?0:20,full?0:20,width,height,NULL,NULL,GetModuleHandleW(NULL),NULL);
        if (!hwnd) return 8;
        DXGI_SWAP_CHAIN_DESC desc={
            .BufferDesc={.Width=width,.Height=height,.Format=DXGI_FORMAT_R8G8B8A8_UNORM},
            .SampleDesc={1,0},.BufferUsage=DXGI_USAGE_RENDER_TARGET_OUTPUT,
            .BufferCount=2,.OutputWindow=hwnd,.Windowed=TRUE,.SwapEffect=DXGI_SWAP_EFFECT_DISCARD};
        if (i) {
            desc.SwapEffect=DXGI_SWAP_EFFECT_FLIP_DISCARD;
            desc.BufferCount=2+!(i%2);
        }
        printf("%s %dx%d buffers=%u\n",i?"FLIP_DISCARD":"DISCARD",width,height,desc.BufferCount);
        ID3D11Device *dev;
        ID3D11DeviceContext *ctx;
        IDXGISwapChain *sc;
        CHECK(D3D11CreateDeviceAndSwapChain(NULL,D3D_DRIVER_TYPE_HARDWARE,NULL,0,NULL,0,D3D11_SDK_VERSION,
            &desc,&sc,&dev,NULL,&ctx));
        IDXGIDevice *dx;
        IDXGIAdapter *adapter;
        DXGI_ADAPTER_DESC ad;
        CHECK(ID3D11Device_QueryInterface(dev,&IID_IDXGIDevice,(void**)&dx));
        CHECK(IDXGIDevice_GetAdapter(dx,&adapter));
        CHECK(IDXGIAdapter_GetDesc(adapter,&ad));
        printf("adapter=%ls %04x:%04x\n",ad.Description,ad.VendorId,ad.DeviceId);
        if (ad.VendorId!=0x15ad) return 9;
        ID3D11Texture2D *tex;
        ID3D11RenderTargetView *rt;
        CHECK(IDXGISwapChain_GetBuffer(sc,0,&IID_ID3D11Texture2D,(void**)&tex));
        CHECK(ID3D11Device_CreateRenderTargetView(dev,(ID3D11Resource*)tex,NULL,&rt));
        int error=bench(sc,ctx,rt,1);
        if (!i && !error) {
            error=bench(sc,ctx,rt,0);
            diagnostics(adapter);
            if (timeBeginPeriod(1)==0) {
                puts("DISCARD period1");
                error |= bench(sc,ctx,rt,1);
                timeEndPeriod(1);
            }
        }
        if (error) {
            printf("device reason=%08lx\n",(unsigned long)ID3D11Device_GetDeviceRemovedReason(dev));
            failed=6;
        }
        ID3D11RenderTargetView_Release(rt);
        ID3D11Texture2D_Release(tex);
        IDXGIAdapter_Release(adapter);
        IDXGIDevice_Release(dx);
        IDXGISwapChain_Release(sc);
        ID3D11DeviceContext_Release(ctx);
        ID3D11Device_Release(dev);
        DestroyWindow(hwnd);
    }
    return failed;
}
