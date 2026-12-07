#include "control_service.hpp"
#include "persistent_bus.hpp"
#include "motion_control.hpp"
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <limits>
#include <poll.h>
#include <sched.h>
#include <sys/mman.h>
#include <set>
#include <sstream>
#include <sys/file.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
namespace robot_maint {
namespace {
volatile std::sig_atomic_t service_stop=0;
volatile std::sig_atomic_t client_stop=0;
void stop_client(int){client_stop=1;}
void stop_service(int){service_stop=1;}
bool valid_iface(const std::string& iface) {
    if(iface.empty()||iface.size()>15)return false;
    for(unsigned char c:iface)if(!((c>='a'&&c<='z')||(c>='A'&&c<='Z')||(c>='0'&&c<='9')||c=='_'||c=='-'||c=='.'||c==':'))return false;
    return true;
}
std::string directory(){return "/tmp/arm_maint-control-"+std::to_string(::geteuid());}
std::string socket_path(const std::string& iface){return directory()+"/"+iface+".sock";}
int connect_service(const std::string& iface) {
    if(!valid_iface(iface)){errno=EINVAL;return -1;}
    const auto path = socket_path(iface);
    struct stat entry{};
    if (::lstat(path.c_str(), &entry) < 0) return -1;
    if (!S_ISSOCK(entry.st_mode) || entry.st_uid != ::geteuid()) {
        errno = EACCES;
        return -1;
    }
    const int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) return -1;
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::memcpy(addr.sun_path,path.c_str(),path.size()+1);
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
        ::fcntl(fd, F_SETFL, 0) < 0) {
        const int error = errno;
        ::close(fd);
        errno = error;
        return -1;
    }
    return fd;
}
std::vector<std::string> words(const std::string& line){std::istringstream in(line);std::vector<std::string> out;std::string s;while(in>>s)out.push_back(s);return out;}
std::string encode(const ControlOptions& o) {
    std::ostringstream out;out<<o.command;
    if(o.all)out<<" --all";
    if(o.detail)out<<" --detail";
    for (const auto& axis : o.axes) out << " --axis " << axis;
    if(o.command=="jog-enabled") {
        out<<(o.degrees?" --delta_deg ":" --delta_count ")<<std::setprecision(17);
        for(std::size_t i=0;i<o.deltas.size();++i){if(i)out<<',';out<<o.deltas[i];}
        out<<" --speed_rpm "<<o.rpm;
    }
    if(o.command=="move-zero")out<<" --speed_rpm "<<std::setprecision(17)<<o.rpm;
    return out.str();
}
bool reply(int fd,bool ok,const std::string& message) {
    const std::string payload=(ok?"OK\n":"ERR\n")+message+"\n";
    return ::send(fd,payload.data(),payload.size(),MSG_NOSIGNAL|MSG_DONTWAIT)
        == static_cast<ssize_t>(payload.size());
}
bool runtime_directory(std::string& error) {
    const auto path=directory();
    if(::mkdir(path.c_str(),0700)!=0&&errno!=EEXIST){error="无法创建 PDO 服务目录";return false;}
    struct stat st{};
    if(::lstat(path.c_str(),&st)||!S_ISDIR(st.st_mode)||st.st_uid!=::geteuid()||(st.st_mode&077)!=0){error="PDO 服务目录所有者或权限异常";return false;}
    return true;
}
struct Client {
    int fd{-1};
    std::string input;
    bool pending{false};
    bool final_target_queued{false};
    MotionTicket ticket;
    std::chrono::steady_clock::time_point connected{std::chrono::steady_clock::now()};
};
int service(const std::string& iface,int lock_fd,int& ready_fd,const std::vector<std::string>& initial_axes) {
    (void)lock_fd; // Kept open for the lifetime of this sole bus owner.
    std::signal(SIGHUP,SIG_IGN);
    std::signal(SIGPIPE,SIG_IGN);::prctl(PR_SET_NAME,"arm_maint_pdo",0,0,0);
    auto startup_error=[&](const std::string& message){
        std::cerr<<"[启动失败] "<<message<<'\n';
        const auto s="ERR "+message+"\n";
        if(::write(ready_fd,s.data(),s.size())!=static_cast<ssize_t>(s.size()))
            std::cerr<<"无法发送启动错误通知\n";
    };
    PersistentPdoBus bus(iface);std::string error;
    if (service_stop || client_stop) return 1;
    if(!bus.prepare(initial_axes,error)){startup_error(error);return 1;}
    if (service_stop) return 1;
    MotionControl control(bus.info());std::vector<MotionFeedback> feedback;
    if(!bus.cycle(control.outputs(),feedback)){startup_error("初始 PDO 反馈无效");return 1;}
    control.update(feedback,true);
    std::cerr<<"[启动] 在失能状态下连续验证 PDO 通信 1 秒\n";
    auto warmup_next=std::chrono::steady_clock::now();
    for(int n=0;n<500;++n) {
        if(service_stop)return 1;
        if(!bus.cycle(control.outputs(),feedback)) {
            startup_error("失能状态 PDO 验证失败，WKC="+std::to_string(bus.last_wkc())
                          +" expected="+std::to_string(bus.expected_wkc())+"；"+bus.diagnostics());return 1;
        }
        for (std::size_t i = 0; i < feedback.size(); ++i) {
            if (!control.info()[i].unavailable.empty()) continue;
            const auto& axis = feedback[i];
            if (!axis.valid || axis.mode != 8 || is_operation_enabled(axis.status)) {
                startup_error(control.info()[i].name + " 未确认 PDO 反馈、CSP 模式或失能状态");
                return 1;
            }
        }
        control.update(feedback,true);
        warmup_next+=std::chrono::milliseconds(2);std::this_thread::sleep_until(warmup_next);
    }
    const int listener=::socket(AF_UNIX,SOCK_STREAM|SOCK_CLOEXEC|SOCK_NONBLOCK,0);
    if(listener<0){startup_error("创建控制套接字失败");return 1;}
    sockaddr_un address{};address.sun_family=AF_UNIX;const auto path=socket_path(iface);
    std::memcpy(address.sun_path,path.c_str(),path.size()+1);
    struct stat st{};
    if(::lstat(path.c_str(),&st)==0){if(!S_ISSOCK(st.st_mode)||st.st_uid!=::geteuid()){startup_error("套接字路径异常");::close(listener);return 1;}::unlink(path.c_str());}
    if(::bind(listener,reinterpret_cast<sockaddr*>(&address),sizeof(address))||::listen(listener,8)) {
        startup_error("绑定控制套接字失败");::close(listener);return 1;
    }
    ::chmod(path.c_str(),0600);
    // Keep cyclic traffic responsive to normal desktop workloads. Failure to
    // obtain these privileges is visible; communication protections stay active.
    if(::mlockall(MCL_CURRENT)!=0)
        std::cerr<<"[调度] 锁定当前内存失败: "<<std::strerror(errno)<<'\n';
    else std::cerr<<"[调度] 已锁定当前内存\n";
    sched_param scheduling{};scheduling.sched_priority=10;
    if(::sched_setscheduler(0,SCHED_FIFO,&scheduling)!=0)
        std::cerr<<"[调度] 设置 SCHED_FIFO/10 失败: "<<std::strerror(errno)<<'\n';
    else std::cerr<<"[调度] 使用 SCHED_FIFO/10\n";
    const std::string ready="READY "+std::to_string(::getpid())+"\n";
    const bool notified=::write(ready_fd,ready.data(),ready.size())==static_cast<ssize_t>(ready.size());
    ::close(ready_fd);
    ready_fd = -1;
    if(!notified){::close(listener);::unlink(path.c_str());return 1;}
    std::vector<Client> clients;clients.reserve(16);auto next=std::chrono::steady_clock::now();bool finish=false;
    int final_reply_fd=-1;
    const auto running_since=std::chrono::steady_clock::now();
    std::uint64_t cycles=0;std::int64_t max_cycle_us=0,max_late_us=0;
    const char* failure_reason = nullptr;
    std::int64_t failure_late_us = 0;
    std::int64_t failure_elapsed_ms = 0;
    while(!service_stop&&!finish) {
        const auto now=std::chrono::steady_clock::now();
        const auto late_us=std::chrono::duration_cast<std::chrono::microseconds>(now-next).count();
        const bool active = control.any_active();
        const bool late = late_us > 20000 && active;
        const bool healthy = !late && bus.cycle(control.outputs(), feedback);
        if (!late) ++cycles;
        max_cycle_us=std::max(max_cycle_us,bus.last_cycle_us());
        max_late_us=std::max(max_late_us,static_cast<std::int64_t>(late_us));
        const bool slow_exchange = active && !late && bus.last_cycle_us() > 20000;
        if(!healthy||slow_exchange) {
            finish = true;
            failure_reason = late ? "周期延迟超过20ms"
                           : !healthy ? "WKC不足" : "PDO 交换超过20ms";
            failure_late_us = late_us;
            failure_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now-running_since).count();
            break;
        }
        control.update(feedback, true);
        for(unsigned n=0;n<8;++n) {
            int fd=::accept4(listener,nullptr,nullptr,SOCK_NONBLOCK|SOCK_CLOEXEC);if(fd<0)break;
            if(clients.size()>=16) {
                control.stop_all("控制连接数超限，停止全部目标");
                reply(fd,false,"控制连接数超限，服务正在失能退出");::close(fd);finish=true;break;
            }
            Client client;client.fd=fd;clients.push_back(std::move(client));
        }
        for(auto& client:clients) {
            if(finish){reply(client.fd,false,"PDO 服务正在失能关闭");::close(client.fd);client.fd=-1;continue;}
            char data[512];const auto got=::recv(client.fd,data,sizeof(data),MSG_DONTWAIT);
            if(got==0||(got<0&&errno!=EAGAIN&&errno!=EWOULDBLOCK&&errno!=EINTR)) {
                if(client.pending)control.abort(client.ticket,"请求客户端断开，已取消并失能目标");
                ::close(client.fd);client.fd=-1;continue;
            }
            if(got>0) {
                if(client.pending){reply(client.fd,false,"一个连接只允许一条命令");control.abort(client.ticket,"客户端协议异常");::close(client.fd);client.fd=-1;continue;}
                client.input.append(data,static_cast<std::size_t>(got));
                if(client.input.size()>4096) {
                    reply(client.fd,false,"控制请求超过 4096 字节");
                    ::close(client.fd);client.fd=-1;continue;
                }
            }
            if(!client.pending&&client.input.find('\n')!=std::string::npos) {
                const auto line=client.input.substr(0,client.input.find('\n'));
                ControlOptions options;
                std::vector<int> ids;
                auto args = words(line);
                if (args.size() == 2 && args[0] == "read-pos" && args[1].front() != '-') {
                    args.insert(args.begin() + 1, "--axis");
                }
                bool accepted = parse_control_options(args, options, error);
                if (accepted && options.command == "status") {
                    reply(client.fd, healthy, "PDO 服务 PID=" + std::to_string(::getpid()) + "\n"
                          + bus.diagnostics() + "\n" + control.status({}, options.detail));
                    ::close(client.fd);
                    client.fd = -1;
                    continue;
                }
                if (accepted && options.command == "read-pos") {
                    accepted = options.axes.empty() || resolve_motion_axes(options.axes, control.size(), ids, error);
                    if (accepted) accepted = control.positions(ids, error);
                    reply(client.fd, accepted, error);
                    ::close(client.fd);
                    client.fd = -1;
                    continue;
                }
                if(accepted&&options.command=="start-pdo") {
                    int available=0;
                    for(const auto& axis:control.info())if(axis.unavailable.empty())++available;
                    reply(client.fd,true,"[PDO 通信已建立] 可控制伺服="+std::to_string(available)
                          +"；本命令不执行使能\n"+bus.diagnostics()+"\n"+control.status());
                    ::close(client.fd);client.fd=-1;continue;
                }
                if (accepted && (options.command == "stop-pdo" ||
                                 (options.command == "disable" && options.all))) {
                    final_reply_fd = client.fd;
                    client.fd = -1;
                    finish = true;
                    break;
                }
                if (accepted) accepted = resolve_motion_axes(options.axes, control.size(), ids, error);
                if (accepted && options.command != "disable") {
                    for (const auto& other : clients) {
                        if (!other.pending || other.fd < 0) continue;
                        if (std::any_of(ids.begin(), ids.end(), [&](int id) {
                                return std::find(other.ticket.axes.begin(), other.ticket.axes.end(), id)
                                    != other.ticket.axes.end();
                            })) {
                            accepted = false;
                            error = "目标轴已有未完成的后台控制请求";
                            break;
                        }
                    }
                }
                if(accepted) {
                    if(options.command=="enable")accepted=control.enable(ids,client.ticket,error);
                    else if(options.command=="jog-enabled")accepted=control.jog(ids,options.degrees,options.deltas,options.rpm,client.ticket,error);
                    else if(options.command=="move-zero")accepted=control.move_zero(ids,options.rpm,client.ticket,error);
                    else if(options.command=="disable")accepted=control.disable(ids,client.ticket,error);
                    else {accepted=false;error="不支持的控制命令";}
                }
                if(!accepted){reply(client.fd,false,error);::close(client.fd);client.fd=-1;continue;}
                client.pending = true;
            }
            if(!client.pending&&now-client.connected>std::chrono::seconds(2)) {
                reply(client.fd,false,"请求过长或不完整");::close(client.fd);client.fd=-1;continue;
            }
            if(client.pending) {
                const int result=control.result(client.ticket,error);
                if (result > 0 && !client.final_target_queued &&
                    (client.ticket.verb == "move-zero" || client.ticket.verb == "jog-enabled")) {
                    // Confirm a successful exchange of the final planned target before replying.
                    client.final_target_queued = true;
                    continue;
                }
                if(result!=0) {
                    if (result < 0 && client.ticket.verb == "enable") {
                        control.abort(client.ticket, "使能请求失败，已取消并失能其余目标轴");
                    }
                    const bool delivered = reply(client.fd, result > 0, error);
                    if (!delivered) control.abort(client.ticket, "客户端未收到命令结果");
                    ::close(client.fd);
                    client.fd=-1;
                }
            }
        }
        clients.erase(std::remove_if(clients.begin(),clients.end(),[](const Client& c){return c.fd<0;}),clients.end());
        // Do not send trajectory steps faster than their planned 2ms spacing to catch up.
        next = now + std::chrono::milliseconds(2);
        if (!finish) std::this_thread::sleep_until(next);
    }
    // shutdown() sends CW_SHUTDOWN and confirms disabled feedback before logging.
    bus.shutdown();
    for(auto& client:clients){
        reply(client.fd, false, bus.shutdown_confirmed() ? "PDO 服务已停止，已确认失能"
                                                        : "PDO 服务已停止，失能或 PRE-OP 未确认");
        ::close(client.fd);
    }
    ::close(listener);
    ::unlink(path.c_str());
    ::close(lock_fd);
    if (final_reply_fd >= 0) {
        reply(final_reply_fd, bus.shutdown_confirmed(), bus.shutdown_confirmed()
            ? "[PDO 通信已停止] 网口已释放"
            : "PDO 通信已停止，网口已释放；失能或 PRE-OP 未确认");
        ::close(final_reply_fd);
    }
    if (failure_reason) {
        std::cerr<<"[异常停止] PID="<<::getpid()<<" elapsed_ms="<<failure_elapsed_ms<<" cycle="<<cycles
                 <<" "<<bus.diagnostics()
                 <<" exchange_us="<<bus.last_cycle_us()<<" late_us="<<failure_late_us
                 <<" max_exchange_us="<<max_cycle_us<<" max_late_us="<<max_late_us
                 <<" reason="<<failure_reason<<'\n';
    }
    std::cerr<<"[服务退出] PID="<<::getpid()<<" cycles="<<cycles<<" signal="<<service_stop
             <<" max_exchange_us="<<max_cycle_us<<" max_late_us="<<max_late_us<<'\n';
    return bus.shutdown_confirmed() ? 0 : 1;
}
bool launch(const ControlOptions& initial, std::string& error) {
    if (client_stop) {
        error = "用户中断 PDO 服务启动";
        return false;
    }
    const auto& iface = initial.iface;
    if (!runtime_directory(error)) return false;
    const auto launch_lock = directory() + "/" + iface + ".lock";
    struct Lock {
        int fd;
        ~Lock() { if (fd >= 0) ::close(fd); }
    } lock{::open(launch_lock.c_str(), O_CREAT | O_RDONLY | O_CLOEXEC | O_NOFOLLOW, 0600)};
    struct stat lock_stat{};
    if (lock.fd < 0 || ::fstat(lock.fd, &lock_stat) != 0 || !S_ISREG(lock_stat.st_mode)
        || ::flock(lock.fd, LOCK_EX | LOCK_NB) != 0) {
        error = "后台 PDO 服务正在启动或运行";
        return false;
    }
    int pipefd[2];if(::pipe2(pipefd,O_CLOEXEC)){error="创建启动通知管道失败";return false;}
    const auto pid=::fork();
    if(pid<0){::close(pipefd[0]);::close(pipefd[1]);error="创建后台 PDO 进程失败";return false;}
    if(pid==0) {
        std::signal(SIGINT, stop_service);
        std::signal(SIGTERM, stop_service);
        ::close(pipefd[0]);
        if (::setsid() < 0) {
            constexpr char message[] = "ERR 无法创建 PDO 后台会话\n";
            if (::write(pipefd[1], message, sizeof(message) - 1) < 0) ::_exit(2);
            ::_exit(1);
        }
        const int nullfd=::open("/dev/null",O_RDONLY);if(nullfd>=0){::dup2(nullfd,STDIN_FILENO);::close(nullfd);}
        const auto log=directory()+"/"+iface+".log";
        const int fd = ::open(log.c_str(), O_WRONLY | O_CREAT | O_APPEND | O_NOFOLLOW | O_NONBLOCK, 0600);
        struct stat log_stat{};
        if (fd < 0 || ::fstat(fd, &log_stat) != 0 || !S_ISREG(log_stat.st_mode)
            || log_stat.st_uid != ::geteuid() || (log_stat.st_mode & 077) != 0
            || ::dup2(fd, STDOUT_FILENO) < 0 || ::dup2(fd, STDERR_FILENO) < 0) {
            constexpr char message[] = "ERR 无法打开 PDO 后台日志\n";
            if (::write(pipefd[1], message, sizeof(message) - 1) < 0) ::_exit(2);
            ::_exit(1);
        }
        if (fd > STDERR_FILENO) ::close(fd);
        // _exit bypasses iostream destruction; flush every startup diagnostic.
        std::cout<<std::unitbuf;std::cerr<<std::unitbuf;
        std::cerr<<"[启动] PDO 服务 PID="<<::getpid()<<" 网口="<<iface<<'\n';
        int result=1;
        try { result=service(iface,lock.fd,pipefd[1],initial.axes); }
        catch(const std::exception& e){
            const std::string message=std::string("ERR PDO 服务异常: ")+e.what()+"\n";
            std::cerr<<message;
            if(pipefd[1] >= 0 && ::write(pipefd[1],message.data(),message.size())!=static_cast<ssize_t>(message.size()))
                std::cerr<<"无法发送启动异常通知\n";
        }
        ::_exit(result);
    }
    ::close(pipefd[1]);
    const auto cancel_startup = [&] {
        ::kill(pid, SIGTERM);
        while (::waitpid(pid, nullptr, 0) < 0 && errno == EINTR) {}
        error = "用户中断 PDO 服务启动，子进程已退出";
        return false;
    };
    // Large buses perform many sequential mailbox reads before the listener exists.
    // Use a deadline and retry EINTR rather than treating an interrupted poll as timeout.
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(120);
    std::string notification;bool timed_out=false;bool read_failed=false;
    while(!client_stop&&notification.find('\n')==std::string::npos&&notification.size()<4096) {
        const auto remaining=std::chrono::duration_cast<std::chrono::milliseconds>(deadline-std::chrono::steady_clock::now()).count();
        if(remaining<=0){timed_out=true;break;}
        pollfd p{pipefd[0],POLLIN,0};
        const int ready=::poll(&p,1,static_cast<int>(std::min<std::int64_t>(remaining, 50)));
        if(ready<0){if(errno==EINTR)continue;read_failed=true;break;}
        if(ready==0)continue;
        char buffer[512];const auto n=::read(pipefd[0],buffer,sizeof(buffer));
        if(n<0){if(errno==EINTR)continue;read_failed=true;break;}
        if(n==0)break;
        notification.append(buffer,static_cast<std::size_t>(n));
    }
    ::close(pipefd[0]);
    if (client_stop) return cancel_startup();
    if(notification.rfind("READY ",0)!=0||notification.find('\n')==std::string::npos) {
        if(notification.rfind("ERR ",0)==0)error=notification.substr(4);
        else if(timed_out)error="PDO 服务启动超过 120 秒";
        else if(read_failed)error="读取 PDO 服务启动通知失败";
        else error="PDO 服务在就绪前退出，未收到完整启动通知";
        // EOF can precede the child becoming waitable by a few instructions.
        // Reap before signalling, preserving the actual crash/exit status.
        bool reaped=false;
        for(int attempt=0;attempt<1000;++attempt) {
            if (client_stop) return cancel_startup();
            int status=0;const auto waited=::waitpid(pid,&status,WNOHANG);
            if(waited==pid) {
                reaped=true;
                if(WIFSIGNALED(status))
                    error+="；子进程被信号 "+std::to_string(WTERMSIG(status))+" ("+::strsignal(WTERMSIG(status))+") 终止";
                else if(WIFEXITED(status))error+="；子进程退出码="+std::to_string(WEXITSTATUS(status));
                break;
            }
            if(waited<0){if(errno==EINTR)continue;if(errno==ECHILD)reaped=true;break;}
            if(timed_out||read_failed)break;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        error+="；后台日志: "+directory()+"/"+iface+".log";
        // An ERR notification means the child is unwinding and performing its
        // Shutdown sequence. Let it release the bus instead of interrupting it.
        if(!reaped&&notification.rfind("ERR ",0)!=0) {
            ::kill(pid,SIGTERM);(void)::waitpid(pid,nullptr,WNOHANG);
        }
        return false;
    }
    return true;
}
}
namespace {

int exchange_request(int fd, const std::string& request, std::string& response, int timeout_ms) {
    const auto message=request+"\n";
    if(::send(fd,message.data(),message.size(),MSG_NOSIGNAL)!=static_cast<ssize_t>(message.size())) {::close(fd);response="发送控制命令失败";return -1;}
    response.clear();const auto end=std::chrono::steady_clock::now()+std::chrono::milliseconds(timeout_ms);
    while(!client_stop&&std::chrono::steady_clock::now()<end) {
        pollfd p{fd,POLLIN,0};const auto ready=::poll(&p,1,100);
        if(ready<0){if(errno==EINTR)continue;break;}if(!ready)continue;
        char bytes[1024];const auto n=::recv(fd,bytes,sizeof(bytes),0);
        if(n==0) {::close(fd);const bool ok=response.rfind("OK\n",0)==0;
            if(response.rfind("ERR\n",0)==0)response.erase(0,4);else if(ok)response.erase(0,3);
            else response="PDO 服务连接中断，命令结果未确认";
            return ok?1:-1;}
        if(n<0){if(errno==EINTR)continue;break;}
        response.append(bytes,static_cast<std::size_t>(n));if(response.size()>16384)break;
    }
    ::close(fd);response=client_stop ? "用户中断请求，后台将取消并失能本次目标轴" : "等待 PDO 服务响应超时或连接失败，命令未确认";return -1;
}
} // namespace

int control_request(const std::string& iface, const std::string& request,
                    std::string& response, int timeout_ms) {
    const int fd = connect_service(iface);
    if (fd >= 0) return exchange_request(fd, request, response, timeout_ms);
    if (errno == ENOENT || errno == ECONNREFUSED) return 0;
    response = "无法连接 PDO 服务: " + std::string(std::strerror(errno));
    return -1;
}

bool parse_control_options(const std::vector<std::string>& args,ControlOptions& o,std::string& error) {
    o={};bool speed=false, long_iface=false, iface_seen=false;
    try {
        for(std::size_t i=0;i<args.size();++i) {
            const auto& arg=args[i];auto value=[&](){if(++i>=args.size())throw std::runtime_error(arg+" 缺少参数");return args[i];};
            if(arg=="enable"||arg=="disable"||arg=="jog-enabled"||arg=="move-zero"||arg=="start-pdo"||arg=="stop-pdo"||arg=="status"||arg=="read-pos") {if(!o.command.empty())throw std::runtime_error("重复命令");o.command=arg;}
            else if(arg=="-i"||arg=="--iface") {
                if (iface_seen) throw std::runtime_error("重复指定网口");
                iface_seen = true;
                long_iface = arg == "--iface";
                o.iface = value();
            } else if (arg == "--detail" || arg == "-v") o.detail = true;
            else if(arg=="--axis") {
                const auto text=value();
                if(text.empty())throw std::runtime_error("空目标轴");
                std::istringstream list(text);std::string axis;
                while(std::getline(list,axis,',')){if(axis.empty())throw std::runtime_error("空目标轴");o.axes.push_back(axis);}
                if(o.axes.empty()||args[i].back()==',')throw std::runtime_error("空目标轴");
            } else if(arg=="--all") {if(o.all)throw std::runtime_error("重复 --all");o.all=true;}
            else if(arg=="--deg"||arg=="--delta_deg"||arg=="--delta_count"||arg=="--speed_rpm") {
                const auto text=value();
                if(arg=="--speed_rpm") {
                    if(speed)throw std::runtime_error("重复转速");
                    std::size_t used=0;o.rpm=std::stod(text,&used);speed=true;
                    if(used!=text.size())throw std::runtime_error("无效转速: "+text);
                } else {
                    if(o.displacement)throw std::runtime_error("只能指定一种位移且不能重复");
                    if(text.empty()||text.back()==',')throw std::runtime_error("位移列表包含空值");
                    o.degrees=arg!="--delta_count";o.displacement=true;
                    std::istringstream list(text);std::string item;
                    while(std::getline(list,item,',')) {
                        if(item.empty())throw std::runtime_error("位移列表包含空值");
                        std::size_t used=0;
                        const double delta=o.degrees?std::stod(item,&used):static_cast<double>(std::stoll(item,&used));
                        if(used!=item.size()||!std::isfinite(delta)
                           ||(!o.degrees&&(delta<std::numeric_limits<std::int32_t>::min()||delta>std::numeric_limits<std::int32_t>::max())))
                            throw std::runtime_error("无效位移: "+item);
                        o.deltas.push_back(delta);
                        if(o.deltas.size()>64)throw std::runtime_error("位移列表最多支持 64 个数值");
                    }
                }
            } else throw std::runtime_error("未知参数: "+arg+"；多轴使用 --axis D18,D19 或重复 --axis");
        }
        if(o.command.empty()||!valid_iface(o.iface))throw std::runtime_error("命令或网卡名称无效");
        if (o.detail && o.command != "status") throw std::runtime_error("仅 status 接受 --detail");
        if(o.command=="start-pdo"||o.command=="stop-pdo") {
            if (long_iface || !o.axes.empty() || o.all) throw std::runtime_error("start-pdo/stop-pdo 仅接受 -i");
        } else if (o.command == "status") {
            if (o.all || !o.axes.empty()) throw std::runtime_error("status 仅接受 --detail");
        } else if ((!o.axes.empty() && o.all) || (o.axes.empty() && !o.all && o.command != "read-pos")) {
            throw std::runtime_error("必须指定 --axis，且不能与 --all 混用");
        }
        if(o.all && o.command!="disable" && o.command!="read-pos")
            throw std::runtime_error("enable/jog-enabled/move-zero 请显式列出目标轴");
        if(o.command=="jog-enabled") {
            if(!o.displacement||o.deltas.empty()||!std::isfinite(o.rpm)||o.rpm<.05||o.rpm>2
               ||!std::any_of(o.deltas.begin(),o.deltas.end(),[](double value){return value!=0;}))
                throw std::runtime_error("点动要求至少一个非零位移和 0.05..2 RPM 的转速");
            if(o.deltas.size()!=1&&o.deltas.size()!=o.axes.size())
                throw std::runtime_error("位移数量 "+std::to_string(o.deltas.size())+" 与目标轴数量 "+std::to_string(o.axes.size())+" 不一致；指定 1 个值表示所有轴相同，或为每个轴依次指定 1 个值");
        } else if(o.command=="move-zero") {
            if(o.displacement)throw std::runtime_error("move-zero 不接受位移参数，目标固定为编码器绝对位置 0");
            if(!std::isfinite(o.rpm)||o.rpm<.05||o.rpm>2)
                throw std::runtime_error("转速范围 0.05..2 RPM");
        } else if(o.displacement||speed)throw std::runtime_error("此命令不接受运动参数");
        std::set<int> syntax_ids;
        for (const auto& axis : o.axes) {
            const int id = axis_name_to_slave(axis, 64);
            if (id < 1) throw std::runtime_error("无效目标轴: " + axis);
            if (!syntax_ids.insert(id).second) throw std::runtime_error(axis + " 重复指定同一目标轴");
        }
    } catch(const std::exception& e){error=e.what();return false;}
    return true;
}
bool check_control_bus_available(const std::string& iface, const std::string& command, std::string& error) {
    const int fd = connect_service(iface);
    if (fd >= 0) {
        ::close(fd);
        error = "后台 PDO 服务正在运行，请先运行 stop-pdo 再执行 " + command;
        return false;
    }
    if (errno == ENOENT || errno == ECONNREFUSED || errno == EINVAL) return true;
    error = "无法检查后台 PDO 服务: " + std::string(std::strerror(errno));
    return false;
}

bool handle_control_cli(int argc, char** argv, int& exit_code) {
    const std::set<std::string> valued_options{
        "-i", "--iface", "--axis", "--ms", "--deg", "--delta_deg", "--delta_count",
        "--speed_rpm", "--index", "--subindex", "--type", "--value"
    };
    std::vector<std::string> args;
    std::vector<std::string> positional;
    std::string command, iface = "eno0";
    bool force_pdo = false, explicit_axis = false, all = false, timed = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") return false;
        if (arg == "--pdo") {
            force_pdo = true;
            continue;
        }
        if (valued_options.count(arg)) {
            if (arg == "--axis") explicit_axis = true;
            if (arg == "--ms") timed = true;
            args.push_back(arg);
            if (i + 1 < argc) {
                const std::string value = argv[++i];
                if (arg == "-i" || arg == "--iface") iface = value;
                args.push_back(value);
            }
        } else if (command.empty() && !arg.empty() && arg.front() != '-') {
            command = arg;
            args.push_back(arg);
        } else if (!command.empty() && (arg.empty() || arg.front() != '-' ||
                   (arg.size() > 1 && arg[1] >= '0' && arg[1] <= '9'))) {
            positional.push_back(arg);
        } else {
            if (arg == "--all") all = true;
            args.push_back(arg);
        }
    }

    const auto fail = [&](const std::string& message) {
        std::cerr << "[错误] " << message << '\n';
        exit_code = 1;
        return true;
    };
    const bool dual = command == "enable" || command == "disable";
    const bool snapshot = command == "status" || command == "read-pos";
    const bool service_only = command == "start-pdo" || command == "stop-pdo" ||
                              command == "jog-enabled" || command == "move-zero";
    if (force_pdo && !dual) return fail("--pdo 仅支持 enable 和 disable");
    if (!dual && !snapshot && !service_only) return false;
    if (dual && explicit_axis && all) return fail("--axis 和 --all 不能同时指定");
    if (force_pdo && timed) return fail("--pdo 不接受 --ms 或位置时长参数");

    struct Connection {
        int fd{-1};
        ~Connection() { if (fd >= 0) ::close(fd); }
    } connection;
    if (!service_only && !force_pdo) {
        // During daemon shutdown the listener stays bound until the NIC is released.
        // Probe without interpreting any response as a successful maintenance command.
        connection.fd = connect_service(iface);
        if (connection.fd < 0) {
            if (errno == ENOENT || errno == ECONNREFUSED || errno == EINVAL) return false;
            return fail("无法检查后台 PDO 服务: " + std::string(std::strerror(errno)));
        }
    }

    if (dual) {
        const std::size_t target_parameters = (!explicit_axis && !all && !force_pdo && !positional.empty()) ? 1 : 0;
        if (command == "enable" && (timed || positional.size() > target_parameters)) {
            return fail(force_pdo ? "--pdo 不接受 --ms 或位置时长参数"
                : "后台 PDO 服务正在运行，不能同时启动前台定时使能，请先 stop-pdo 或去掉时长参数以通过后台服务使能");
        }
        if (timed || positional.size() > target_parameters) return fail("后台失能不接受时长或多余参数");
        if (target_parameters == 1) {
            if (positional[0] == "0" || positional[0] == "all") {
                return fail("后台服务请显式指定 --all 或 --axis");
            }
            args.insert(args.end(), {"--axis", positional[0]});
        }
    } else if (!positional.empty()) {
        return fail(command + " 不接受位置参数");
    }

    ControlOptions options;
    std::string response;
    if (!parse_control_options(args, options, response)) return fail(response);

    client_stop = 0;
    std::signal(SIGINT, stop_client);
    std::signal(SIGTERM, stop_client);
    int result;
    if (connection.fd >= 0) {
        const int fd = connection.fd;
        connection.fd = -1;
        result = exchange_request(fd, encode(options), response, 125000);
    } else {
        result = control_request(options.iface, encode(options), response);
    }
    if (result == 0 && options.command == "start-pdo") {
        if (!launch(options, response)) return fail(response);
        result = control_request(options.iface, encode(options), response);
        if (result == 0) return fail("PDO 服务在启动后退出，请检查后台日志: "
                                     + directory() + "/" + options.iface + ".log");
    }
    if (result == 0 && options.command == "stop-pdo") {
        std::cout << "[成功] [PDO 通信未运行] 无需停止\n";
        exit_code = 0;
        return true;
    }
    if (result == 0) {
        if (snapshot) return fail("后台 PDO 服务已断开，请重试");
        return fail("PDO 通信未运行，目标轴未使能；请先执行 start-pdo -i " + options.iface);
    }
    (result > 0 ? std::cout : std::cerr) << response << '\n';
    exit_code = result > 0 ? 0 : 1;
    return true;
}

} // namespace robot_maint
