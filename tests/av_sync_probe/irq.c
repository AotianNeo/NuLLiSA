/* Standalone, real-time kernel ETW sampler. Never stop a preexisting session. */
#include <windows.h>
#include <evntrace.h>
#include <evntcons.h>
#include <psapi.h>
#include <stdio.h>
static struct {
 EVENT_TRACE_PROPERTIES p;
 char name[1024];
} props;
static TRACEHANDLE reader;
static LARGE_INTEGER freq;
static LPVOID bases[2048];
static DWORD modules;
static struct stat { unsigned n; double max,total; } stats[2049][2];
static unsigned cpu[64][2];
static void WINAPI event(PEVENT_RECORD e){
 unsigned op=e->EventHeader.EventDescriptor.Opcode;
 if(e->EventHeader.ProviderId.Data1!=0xce1dbfb4 || op<66 || op>69 || e->UserDataLength<16)return;
 unsigned type=op==67;
 UINT64 data[2];memcpy(data,e->UserData,16);
 double ms=(e->EventHeader.TimeStamp.QuadPart-(double)data[0])*1000/freq.QuadPart;
 if(ms<0||ms>60000)return;
 unsigned j=modules;
 for(unsigned i=0;i<modules;i++)
  if((UINT64)bases[i]<=data[1] && (j==modules || bases[i]>bases[j]))j=i;
 struct stat *s=&stats[j][type];
 s->n++;s->total+=ms;if(ms>s->max)s->max=ms;
 if(e->BufferContext.ProcessorNumber<64)cpu[e->BufferContext.ProcessorNumber][type]++;
}
static DWORD WINAPI run(void *ctx){return ProcessTrace(&reader,1,NULL,NULL);}
int main(void){
 QueryPerformanceFrequency(&freq);
 DWORD bytes;
 if(!EnumDeviceDrivers(bases,sizeof bases,&bytes)||bytes>sizeof bases)return 1;
 modules=bytes/sizeof(void*);
 TRACEHANDLE session;
 EVENT_TRACE_PROPERTIES *p=&props.p;
 p->Wnode.BufferSize=sizeof props;
 p->Wnode.Flags=WNODE_FLAG_TRACED_GUID;
 p->Wnode.ClientContext=1;
 GUID g={0x9e814aad,0x3204,0x11d2,{0x9a,0x82,0,0x60,0x08,0xa8,0x69,0x39}};
 p->Wnode.Guid=g;
 p->LogFileMode=EVENT_TRACE_REAL_TIME_MODE;
 p->EnableFlags=EVENT_TRACE_FLAG_DPC|EVENT_TRACE_FLAG_INTERRUPT;
 p->LoggerNameOffset=sizeof *p;
 ULONG rc=StartTraceA(&session,KERNEL_LOGGER_NAMEA,p);
 printf("ETW start=%lu modules=%lu\n",rc,modules);
 if(rc)return 1;
 EVENT_TRACE_LOGFILEA log={0};
 log.LoggerName=KERNEL_LOGGER_NAMEA;
 log.ProcessTraceMode=PROCESS_TRACE_MODE_REAL_TIME|PROCESS_TRACE_MODE_EVENT_RECORD|PROCESS_TRACE_MODE_RAW_TIMESTAMP;
 log.EventRecordCallback=event;
 reader=OpenTraceA(&log);
 HANDLE worker=NULL;
 if(reader!=INVALID_PROCESSTRACE_HANDLE){
  worker=CreateThread(NULL,0,run,NULL,0,NULL);
  if(worker)Sleep(15000);
 }
 rc=ControlTraceA(session,NULL,p,EVENT_TRACE_CONTROL_STOP);
 printf("ETW stop=%lu lost=%lu\n",rc,p->EventsLost);
 if(!worker)return 1;
 WaitForSingleObject(worker,5000);CloseTrace(reader);
 for(int i=0;i<8;i++)printf("cpu%d DPC=%u ISR=%u\n",i,cpu[i][0],cpu[i][1]);
 for(unsigned i=0;i<=modules;i++){
  char name[256]="unknown";
  if(!stats[i][0].n&&!stats[i][1].n)continue;
  if(i<modules)GetDeviceDriverBaseNameA(bases[i],name,sizeof name);
  printf("%s DPC=%u max_ms=%.6f ISR=%u max_ms=%.6f\n",name,stats[i][0].n,stats[i][0].max,stats[i][1].n,stats[i][1].max);
 }
 return 0;
}
