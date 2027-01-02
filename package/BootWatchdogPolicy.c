// SPDX-License-Identifier: MIT
// Explicit temporary bring-up policy for an unavailable watchdog backend and macOS background daemon debloat.
// Runs after writable scratch Data mounts, before the unchanged launchd exec.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/sysproto.h>
#include <sys/fcntl.h>
#include <sys/stat.h>
#include <pexpert/pexpert.h>

extern void native_keystore_probe(void);

static const char policy_head[] =
 "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
 "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
 "<plist version=\"1.0\"><dict>";
static const char policy_watchdogd[]="<key>com.apple.watchdogd</key><true/>";
static const char policy_tail[]="</dict></plist>\n";

// lite=1: background cloud/AI/Siri/telemetry/photo/location daemons that have nothing useful to do on this tablet
// and otherwise burn multiple CPU cores and trigger Jetsam/swap storms during boot and multi-window desktop use.
static const char lite_jobs[] __attribute__((section("__DATA_CONST,__const"))) =
 "com.apple.identityservicesd,com.apple.locationd,com.apple.CommCenter,"
 "com.apple.photoanalysisd,com.apple.mediaanalysisd,com.apple.mediastream.mstreamd,com.apple.icloud.searchpartyd,"
 "com.apple.findmy.findmybeaconingd,com.apple.familycircled,com.apple.financed,com.apple.softwareupdateservicesd,"
 "com.apple.ndoagent,com.apple.biomesyncd,com.apple.email.maild,com.apple.amsengagementd,com.apple.adid,com.apple.eyereliefd,"
 "com.apple.fairplayd.A2,com.apple.passd,com.apple.mobile.obliteration,com.apple.coreduetd,"
 "com.apple.PerfPowerServices,com.apple.PerfPowerServicesExtended,com.apple.perfpowermetricd,com.apple.siriinferenced,"
 "com.apple.siriknowledged,com.apple.siriactionsd,com.apple.duetexpertd,com.apple.modelcatalogd,"
 "com.apple.analyticsd,com.apple.ReportMemoryException,com.apple.ReportCrash,"
 "com.apple.triald.system,com.apple.corespotlightd,com.apple.routined,com.apple.suggestd";

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// Always-off macOS 27.3 system diagnostic/crash-loop/telemetry daemons (overridable via enable-jobs=<label>).
static const char macos_disabled_jobs[] __attribute__((section("__DATA_CONST,__const"))) =
 "com.apple.ReportMemoryException,com.apple.ReportCrash,com.apple.analyticsd,"
 "com.apple.PerfPowerServices,com.apple.PerfPowerServicesExtended,com.apple.perfpowermetricd,"
 "com.apple.coreduetd,com.apple.fairplayd.A2,com.apple.triald.system,com.apple.corespotlightd";

// UID 501 (first macOS admin user) LaunchAgents that live in disabled.501.plist rather than system disabled.plist.
// Verified directly in live SM-X700 top captures (intelligenceflowd 12%, routined 11%, siriinferenced 11%, duetexpertd 7%, Siri 6%, biomesyncd 6%).
static const char macos_user_lite_jobs[] __attribute__((section("__DATA_CONST,__const"))) =
 "com.apple.intelligenceflowd,com.apple.routined,com.apple.siriinferenced,com.apple.siriknowledged,"
 "com.apple.siriactionsd,com.apple.assistantd,com.apple.Siri.agent,com.apple.SiriTTSTrainingAgent,"
 "com.apple.duetexpertd,com.apple.biomesyncd,com.apple.photoanalysisd,com.apple.mediaanalysisd,"
 "com.apple.suggestd,com.apple.triald,com.apple.modelcatalogd,com.apple.corespotlightd,"
 "com.apple.intelligenceplatformd,com.apple.generativeexperiencesd,com.apple.ReportCrash,"
 "com.apple.PerfPowerTelemetryClientRegistrationService,com.apple.backgroundassets.user";
#endif

// Board always-on kernel switches (pexpert/gen/bootargs.c reads them after DarwinBoot's command line, which always wins).
// Keeps DarwinBoot's <1024 B command line short while applying consistent scheduler/VM/hygiene/vmm-hide settings.
// Userland Metal switches (gpu-addon, gpu-owned-coherent, fb-gpu, fb-bgra, no-lc) remain in board.toml kernel_args so kern.bootargs carries them.
char PE_builtin_boot_args[]=
 "owner-staged-apps=1 owner-dataprotect=1 "
 "sched_preemption_disable_debug_mode=0 interrupt-masked-debug-mode=0 validation_disables=0x11040"
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
 " lite=1 disable-watchdogd=1 disable-jobs=com.apple.cameracaptured"
 " timebase-user=1 cs-lazy=1 armcpu-edge=1 edge-pe-spill=1 boot-payload-release=1"
 " acm_fastsim=1 vm-swapin-io=1 vm_compression_limit=163840 vm_swap_high_pct=65"
 " exec-env=iconservicesagent:CI_ENABLE_MPS=0"
 " vmm-hide=adid,fairplayd,fairplaydeviceidentityd,akd,corebrightnessd,apsd,identityservicesd,imagent,AirPlayXPCHelper,AirPlayUIAgent,sharingd,rapportd,ControlCenter,wifip2pd,Weather,WeatherWidget"
#else
 " disable-jobs=com.apple.cameracaptured"
#endif
 ;

static char policy[6144],jobs[512],enable_jobs[256];
volatile int sheng_watchdog_policy_status=-1;

static int sheng_boot_setup_reset(proc_t p,uint64_t scratch) {
 static const char *const files[]={
  "/private/var/mobile/Library/Preferences/com.apple.purplebuddy.plist",
  "/private/var/mobile/Library/Preferences/com.apple.purplebuddy.notbackedup.plist"};
 for(unsigned i=0;i<sizeof(files)/sizeof(files[0]);++i) {
  int32_t result=0;
  int error=copyout(files[i],scratch,strlen(files[i])+1);
  if(error)return error;
  struct unlink_args rm={.path=scratch};
  error=unlink(p,&rm,&result);
  if(error && error!=ENOENT)return error;
 }
 return 0;
}

static int job_in_list(const char *list,const char *start,size_t len) {
 for(const char *p=list;*p;) {
  const char *q=p;while(*q && *q!=',')++q;
  if((size_t)(q-p)==len && !memcmp(p,start,len))return 1;
  p=*q?q+1:q;
 }
 return 0;
}

static int append_job_state(const char **cursor,int disabled) {
 const char *c=*cursor,*e=c;while(*e && *e!=',')++e;
 if(e>c) {
  if(strlcat(policy,"<key>",sizeof(policy))>=sizeof(policy))return EINVAL;
  size_t at=strlen(policy);if(at+(size_t)(e-c)+1>=sizeof(policy))return EINVAL;
  memcpy(policy+at,c,(size_t)(e-c));policy[at+(size_t)(e-c)]=0;
  if(strlcat(policy,disabled?"</key><true/>":"</key><false/>",sizeof(policy))>=sizeof(policy))return EINVAL;
 }
 *cursor=*e?e+1:e;return 0;
}

static int append_job_filtered(const char *list,const char *skip_a,const char *skip_b) {
 for(const char *c=list;*c;) {
  const char *e=c;while(*e && *e!=',')++e;
  size_t len=(size_t)(e-c);
  if(len && ((skip_a && job_in_list(skip_a,c,len)) || (skip_b && job_in_list(skip_b,c,len)))) {
   c=*e?e+1:e;continue;
  }
  int err=append_job_state(&c,1);
  if(err)return err;
 }
 return 0;
}

static int write_policy_file(proc_t p,uint64_t scratch,const char *path) {
 int error=0,fd=-1;int32_t result=0;
 if((error=copyout(path,scratch,strlen(path)+1)))goto out;
 struct open_args op={.path=scratch,.flags=O_WRONLY|O_CREAT|O_TRUNC|O_NOFOLLOW,.mode=0644};
 if((error=open(p,&op,&result)))goto out;
 fd=result;
 // Scratch page keeps cache-mount env slots at +0x400..+0x600; stage through +0x200 in 0x1f0-byte pieces.
 for(size_t sent=0,total=strlen(policy);sent<total;) {
  size_t piece=total-sent<0x1f0?total-sent:0x1f0;
  if((error=copyout(policy+sent,scratch+0x200,piece)))goto out;
  struct write_args wr={.fd=fd,.cbuf=scratch+0x200,.nbyte=piece};
  user_ssize_t written=0;
  if((error=write(p,&wr,&written)))goto out;
  if(written!=(user_ssize_t)piece){error=EIO;goto out;}
  sent+=piece;
 }
 struct fchown_args owner={.fd=fd,.uid=0,.gid=0};
 if((error=fchown(p,&owner,&result)))goto out;
 struct fchmod_args mode={.fd=fd,.mode=0644};
 if((error=fchmod(p,&mode,&result)))goto out;
 struct fsync_args sync={.fd=fd};
 if((error=fsync(p,&sync,&result)))goto out;
 struct fstat64_args sa={.fd=fd,.ub=scratch+0x800};struct stat64 st={0};
 if((error=sys_fstat64(p,&sa,&result)) || (error=copyin(sa.ub,&st,sizeof(st))))goto out;
 if(st.st_uid!=0 || st.st_gid!=0 || !S_ISREG(st.st_mode) || (st.st_mode&0777)!=0644 || st.st_size!=(off_t)(strlen(policy)))error=EINVAL;
out:
 if(fd>=0){struct close_args cl={.fd=fd};int e=sys_close(p,&cl,&result);if(!error)error=e;}
 return error;
}

int sheng_boot_watchdog_policy(void *process, uint64_t scratch) {
 proc_t p=process;
 // Publish the owned AppleKeyStore (sheng-aks) before launchd opens the keybag.
 native_keystore_probe();
 int enabled=0,error=0;int32_t result=0;
 PE_parse_boot_argn("disable-watchdogd",&enabled,sizeof(enabled));
 if(!PE_parse_boot_argn("disable-jobs",jobs,sizeof(jobs)))jobs[0]=0;jobs[sizeof(jobs)-1]=0;
 if(!PE_parse_boot_argn("enable-jobs",enable_jobs,sizeof(enable_jobs)))enable_jobs[0]=0;enable_jobs[sizeof(enable_jobs)-1]=0;
 int lite=0;PE_parse_boot_argn("lite",&lite,sizeof(lite));if(lite!=1 && lite!=2)lite=0;
 if(enabled!=1)enabled=0;
 for(const char *c=jobs;*c;++c)if(!((*c>='a'&&*c<='z')||(*c>='A'&&*c<='Z')||(*c>='0'&&*c<='9')||*c=='.'||*c=='-'||*c==','))return EINVAL;
 for(const char *c=enable_jobs;*c;++c)if(!((*c>='a'&&*c<='z')||(*c>='A'&&*c<='Z')||(*c>='0'&&*c<='9')||*c=='.'||*c=='-'||*c==','))return EINVAL;
 int setup=0,reset=0;
 PE_parse_boot_argn("setup",&setup,sizeof(setup));
 PE_parse_boot_argn("data-reset",&reset,sizeof(reset));
 if(reset==2)setup=1;
 if(setup==1 && (error=sheng_boot_setup_reset(p,scratch))) {
  sheng_watchdog_policy_status=error;
  printf("sheng setup flags reset failed: %d\n",error);
  return error;
 }
 if(setup==1)printf("sheng setup flags reset: Hello page on this boot\n");
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
 const int has_macos_defaults=1;
#else
 const int has_macos_defaults=0;
#endif
 if(!enabled && !jobs[0] && !enable_jobs[0] && !lite && !has_macos_defaults)return 0;

 const char *directory="/private/var/db/com.apple.xpc.launchd";
 if((error=copyout(directory,scratch,strlen(directory)+1)))goto done;
 struct mkdir_args md={.path=scratch,.mode=0755};
 error=mkdir(p,&md,&result);
 if(error && error!=EEXIST)goto done;

 policy[0]=0;
 if(strlcat(policy,policy_head,sizeof(policy))>=sizeof(policy)){error=EINVAL;goto done;}
 if(enabled && strlcat(policy,policy_watchdogd,sizeof(policy))>=sizeof(policy)){error=EINVAL;goto done;}
 if(lite && (error=append_job_filtered(lite_jobs,enable_jobs,NULL)))goto done;
 if(lite==2) {
  const char *icon_agent="com.apple.iconservices.iconservicesagent";
  if((error=append_job_filtered(icon_agent,enable_jobs,NULL)))goto done;
 }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
 if((error=append_job_filtered(macos_disabled_jobs,lite?lite_jobs:NULL,enable_jobs)))goto done;
#endif
 if((error=append_job_filtered(jobs,enable_jobs,NULL)))goto done;
 for(const char *c=enable_jobs;*c;) {if((error=append_job_state(&c,0)))goto done;}
 if(strlcat(policy,policy_tail,sizeof(policy))>=sizeof(policy)){error=EINVAL;goto done;}

 if((error=write_policy_file(p,scratch,"/private/var/db/com.apple.xpc.launchd/disabled.plist")))goto done;

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
 if(lite) {
  policy[0]=0;
  if(strlcat(policy,policy_head,sizeof(policy))>=sizeof(policy)){error=EINVAL;goto done;}
  if((error=append_job_filtered(macos_user_lite_jobs,enable_jobs,NULL)))goto done;
  for(const char *c=enable_jobs;*c;) {if((error=append_job_state(&c,0)))goto done;}
  if(strlcat(policy,policy_tail,sizeof(policy))>=sizeof(policy)){error=EINVAL;goto done;}
  int uerr=write_policy_file(p,scratch,"/private/var/db/com.apple.xpc.launchd/disabled.501.plist");
  if(uerr)printf("gts8 launch policy: disabled.501.plist write rc=%d\n",uerr);
 }
#endif

 // A real empty migration marker selects the qualified modern override loader.
 {
  const char *marker="/private/var/db/com.apple.xpc.launchd/disabled.migrated";
  error=copyout(marker,scratch,strlen(marker)+1);
  if(!error) {
   struct open_args mark={.path=scratch,.flags=O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,.mode=0644};
   error=open(p,&mark,&result);
   if(!error){struct close_args cl={.fd=result};error=sys_close(p,&cl,&result);}
   else if(error==EEXIST)error=0;
  }
 }
done:
 sheng_watchdog_policy_status=error;
 if(lite==2 && !error)printf("sheng launch policy: disabled com.apple.iconservices.iconservicesagent\n");
 printf("sheng bring-up watchdogd launch policy: %d (lite=%d)\n",error,lite);
 return error;
}
