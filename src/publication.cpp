#include "publication.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <regex>
#include <set>
#include <sstream>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#if defined(__linux__)
#include <sys/syscall.h>
#include <linux/fs.h>
#elif defined(__APPLE__)
#include <stdio.h>
#endif

namespace project_a {
namespace fs=std::filesystem;
namespace {
const std::string marker=".cfg03-run";
const std::string pending=".cfg03-pending";
const std::string last="Last_Attempt.json";
const std::set<std::string> common={"Input_Config.ini","Effective_Config.ini","Derived_Parameters.csv",
    "Precision_Summary.csv","Machine_Axis_Trajectory.csv","NC_Block_Mapping.csv"};

void require(bool ok,const std::string& msg) {
    if(!ok) throw std::runtime_error(msg);
}
bool present(const fs::path& p) {return fs::symlink_status(p).type()!=fs::file_type::not_found;}
void guard(const fs::path& p) {require(!fs::is_symlink(fs::symlink_status(p)),"unsafe symlink: "+p.string());}
void checkInput(const fs::path& root,const fs::path& file) {
    guard(root);
    const auto relative=fs::weakly_canonical(file).lexically_relative(root);
    require(!relative.empty() && *relative.begin()=="..","configuration overlaps output root");
}
std::string newId(){
    return std::to_string(std::chrono::system_clock::now().time_since_epoch().count())+"-"+std::to_string(::getpid());
}
std::string markerId(const fs::path& p) {
    guard(p);
    require(fs::is_regular_file(p)&&fs::file_size(p)<64,"unmanaged publication marker");
    auto s=readTextFile(p);
    require(std::regex_match(s,std::regex("[0-9]+-[0-9]+")),"unknown publication id");
    return s;
}
std::string currentId(const fs::path& root) {
    const auto view=root/"latest";
    if(!present(view)) return "NONE";
    guard(view);
    const auto id=markerId(view/marker);
    for(const auto& item:fs::directory_iterator(view)){
        const auto n=item.path().filename().string();
        require(!item.is_symlink()&&item.is_regular_file()&&(common.count(n)||n==marker||
            n=="machining.nc"||n=="machining.cn"||n=="Run_Manifest.json"),"unexpected latest entry: "+n);
    }
    return id;
}
void createExclusive(const fs::path& p,const std::string& text){
    int fd=::open(p.c_str(), O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0644);
    require(fd>=0,"cannot create "+p.string());
    auto n=::write(fd,text.data(),text.size());
    const int closed=::close(fd);
    if(closed!=0 || n!=static_cast<ssize_t>(text.size())) {
        fs::remove(p);
        throw std::runtime_error("short write or close failed: "+p.string());
    }
}
void status(const fs::path& root,const std::string& state,const std::string& success){
    auto p=root/last;
    if(present(p)) {
        guard(p);
        require(fs::is_regular_file(p)&&fs::file_size(p)<4096&&
            readTextFile(p).rfind("{\"owner\":\"CFG03\",",0)==0,"unmanaged Last_Attempt.json");
    }
    const auto tmp=root/(".attempt-"+newId());
    auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    createExclusive(tmp,"{\"owner\":\"CFG03\",\"status\":\""+state+"\",\"latest_run_id\":\""+success+
                    "\",\"unix_ms\":"+std::to_string(ms)+"}\n");
    fs::rename(tmp,p);
}
void fault(const char* name){
#ifdef CFG03_TEST_FAULTS
    const auto f=std::getenv("CFG03_INJECT");
    if(f && std::string(f)==name) {
        if(std::string(name)=="readback") writeTextFile("outputs/Effective_Config.ini","corrupt");
        else if(std::string(name)=="close") throw std::runtime_error("injected close error");
        else std::_Exit(71);
    }
#else
    (void)name;
#endif
}
// Never overwrite a nonempty directory with an ordinary rename.
void commit(const fs::path& from,const fs::path& to){
    if(!present(to)){fs::rename(from,to);return;}
#if defined(__linux__) && defined(SYS_renameat2)
    if(::syscall(SYS_renameat2,AT_FDCWD,from.c_str(),AT_FDCWD,to.c_str(),RENAME_EXCHANGE)==0) return;
#elif defined(__APPLE__)
    if(::renamex_np(from.c_str(),to.c_str(),RENAME_SWAP)==0) return;
#else
    throw std::runtime_error("atomic directory exchange unavailable");
#endif
    throw std::system_error(errno,std::generic_category(),"snapshot exchange failed");
}
// The journal identifies a prepared history record. The latest marker is the commit witness.
void recover(const fs::path& root,const std::string& success){
    if(!present(root/pending)) return;
    auto id=markerId(root/pending);
    auto h=root/"history"/("run-"+id);
    guard(h);
    if(present(h)){
        require(markerId(h/marker)==id,"pending history marker mismatch");
        if(id!=success){
            auto q=root/(".interrupted-"+id);
            require(!present(q),"interrupted run collision");
            fs::rename(h,q);
        }
    }
    status(root,id==success?"PASS":"FAIL",success);
    fs::remove(root/pending);
    std::cerr<<"RECOVERY="<<id<<" committed="<<(id==success)<<'\n';
}
std::string named(std::string manifest,const std::string& file){
    const std::string field="\"nc_file\": \"";
    auto pos=manifest.find(field);
    require(pos!=std::string::npos,"missing manifest nc_file");
    pos+=field.size();
    return manifest.replace(pos,manifest.find('"',pos)-pos,file);
}
void copyChecked(const fs::path& src,const fs::path& dst){
    fs::copy_file(src,dst);
    require(fs::file_size(src)==fs::file_size(dst)&&!fs::equivalent(src,dst),"copy failed");
    std::ifstream a(src,std::ios::binary), b(dst,std::ios::binary);
    char x[32768],y[32768];
    do{
        a.read(x,sizeof x);b.read(y,sizeof y);
        require(!a.bad()&&!b.bad()&&a.gcount()==b.gcount()&&std::equal(x,x+a.gcount(),y),"snapshot readback mismatch");
    }while(a&&b);
    require(a.eof()&&b.eof(),"snapshot read error");
}
}
std::string dialectName(const Config& c) {
    return c.xzb_candidate?"GM5_XZB_CANDIDATE":c.fullDiameter()?"CUSTOMER_SIM_GCODE_R02":"CUSTOMER_SIM_GCODE_V1";
}
void DirectoryLock::acquire(const fs::path& root){
    fd_=::open(root.c_str(),O_RDONLY|O_DIRECTORY|O_NOFOLLOW);
    require(fd_>=0,"unsafe or inaccessible output root");
    require(::flock(fd_,LOCK_EX|LOCK_NB)==0,"output root busy");
}
DirectoryLock::~DirectoryLock(){if(fd_>=0) ::close(fd_);}

RunDirectory::RunDirectory(const Config& c,const fs::path& input,bool geometry)
    :cfg_(c),cwd_(fs::current_path()),root_(cwd_/c.output_directory),id_(newId()),geometry_(geometry){
    checkInput(root_,input);
    fs::create_directory(root_);
    lock_.acquire(root_);
    stage_=root_/(".cfg03-stage-"+id_);
    snapshot_=root_/(".snapshot-"+id_);
    if(!geometry_){
        guard(root_/"history");
        fs::create_directory(root_/"history");
        const auto prev=currentId(root_);
        recover(root_,prev);
        status(root_,"IN_PROGRESS",prev);
    }
    require(fs::create_directory(stage_),"run stage collision");
    fs::current_path(stage_);
}
RunDirectory::~RunDirectory(){
    std::error_code ec;
    fs::current_path(cwd_,ec);
    if(!committed_){
        fs::remove_all(stage_,ec);
        // Only remove a verified private snapshot from this transaction.
        try{if(present(snapshot_) && !fs::is_symlink(snapshot_)&&markerId(snapshot_/marker)==id_)fs::remove_all(snapshot_,ec);}catch(...){}
    }
}
void RunDirectory::publish(){
    if(geometry_){
        fs::current_path(cwd_);
        auto dir=root_/("geometry-"+id_);
        require(!present(dir),"geometry directory collision");
        fs::rename(stage_,dir);committed_=true;
        std::cout<<"RUN_DIRECTORY="<<dir.string()<<"\nPUBLISH_STATUS=NOT APPLICABLE\n";
        return;
    }
    fault("close");fault("readback");
    const std::string alias=cfg_.fullDiameter()?"CUSTOMER_VSIM_001_SIM_ONLY.nc":"CUSTOMER_VSIM_001_SIM_ONLY.cn";
    const std::string target=cfg_.fullDiameter()?"machining.nc":"machining.cn";
    const auto hash=sha256(readTextFile(alias));
    auto manifest=readTextFile("outputs/Run_Manifest.json");
    require(manifest.find("\"nc_sha256\": \""+hash+"\"")!=std::string::npos &&
        readTextFile("Effective_Config.ini")==effectiveConfigText(cfg_)&&
        readTextFile("Input_Config.ini")==cfg_.source_config_text,"staged readback mismatch");
    const auto eff=sha256(effectiveConfigText(cfg_));
    require(manifest.find(eff)!=std::string::npos && manifest.find(cfg_.source_sha256)!=std::string::npos,"config digest mismatch");
    std::ifstream rows("NC_Block_Mapping.csv");
    std::string line;std::getline(rows,line);
    std::size_t count=0;
    while(std::getline(rows,line)){
        require(line.find(eff)!=std::string::npos,"unbound mapping row");
        ++count;
    }
    require(rows.eof()&&count>1&&manifest.find("\"nodes\": "+std::to_string(count)+",")!=std::string::npos,"mapping count mismatch");
    manifest.insert(1,"\n  \"run_id\": \""+id_+"\",\n  \"dialect\": \""+dialectName(cfg_)+
        "\",\n  \"segments\": "+std::to_string(count-1)+",");
    writeTextFile("outputs/Run_Manifest.json",manifest);
    const auto rootManifest=named(manifest,alias);
    writeTextFile(stage_/"Run_Manifest.json",rootManifest);
    require(readTextFile("Run_Manifest.json")==rootManifest&&readTextFile("outputs/Run_Manifest.json")==manifest,"manifest readback mismatch");
    createExclusive(stage_/marker,id_);
    require(fs::create_directory(snapshot_),"snapshot collision");
    createExclusive(snapshot_/marker,id_);
    for(auto& f:common)copyChecked(stage_/f,snapshot_/f);
    copyChecked(stage_/alias,snapshot_/target);
    const auto view=named(manifest,target);
    writeTextFile(snapshot_/"Run_Manifest.json",view);
    require(readTextFile(snapshot_/"Run_Manifest.json")==view,"latest manifest mismatch");
    fs::current_path(cwd_);
    const auto history=root_/"history"/("run-"+id_);
    const auto latest=root_/"latest";
    require(!present(history),"history collision");
    currentId(root_);
    createExclusive(root_/pending,id_);
    fs::rename(stage_,history);
    fault("interrupt");
    commit(snapshot_,latest);
    committed_=true;
    fault("after_commit");
    try {
        status(root_,"PASS",id_);
        fs::remove(root_/pending);
        if(present(snapshot_)) fs::remove_all(snapshot_);
    }catch(const std::exception& e){std::cerr<<"COMMITTED_STATUS_WARNING="<<e.what()<<'\n';}
    std::cout<<"RUN_ID="<<id_<<"\nNC_SHA256="<<hash<<"\nRUN_DIRECTORY="<<history.string()
             <<"\nLATEST_NC="<<(latest/target).string()<<"\nPUBLISH_STATUS=PASS\n";
}
void reportRejected(const fs::path& root,const fs::path& input) noexcept{
    std::cerr<<"PUBLISH_STATUS=FAIL (no new publication)\n";
    try{
        if(root.empty()||!std::regex_match(root.string(),std::regex("outputs(_[A-Za-z0-9_-]{1,48})?")))return;
        auto dir=fs::absolute(root);
        checkInput(dir,input);
        fs::create_directory(dir);
        DirectoryLock lock;lock.acquire(dir);
        auto prev=currentId(dir);
        std::cerr<<"PREVIOUS_SUCCESS_RUN_ID="<<prev<<'\n';
        guard(dir/"history");
        recover(dir,prev);status(dir,"FAIL",prev);
    }catch(const std::exception& e){std::cerr<<"STATUS_UNAVAILABLE="<<e.what()<<'\n';}
}
}
