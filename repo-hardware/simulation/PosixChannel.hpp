#pragma once
#ifndef __linux__
#error "This POSIX transport requires Linux; Windows builds test mailbox ownership separately"
#endif
#include "Mailbox.hpp"
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <new>
#include <stdexcept>
#include <string>
namespace simulator {
// Linux lock-free shared atomic implementation only; not a portable network ABI.
// Constructor/destructor are non-RT; only box.TryRead/TryWrite run in the cycle.
template<class T> class PosixChannel {
 std::string name_;
 int fd_=-1;
 Mailbox<T>* data_=nullptr;
 bool owner_=false;
public:
 PosixChannel(const std::string& name,bool create):name_(name),owner_(create) {
  if(name.empty()||name[0]!='/'||name.find('/',1)!=std::string::npos) throw std::runtime_error("invalid shm name");
  fd_=shm_open(name.c_str(),O_RDWR|(create?(O_CREAT|O_EXCL):0),0600);
  if(fd_<0) throw std::runtime_error("shm_open failed (existing regions are never removed): "+name);
  if(create&&ftruncate(fd_,sizeof(Mailbox<T>))!=0) { cleanup(); throw std::runtime_error("ftruncate failed"); }
  struct stat st{};
  if(fstat(fd_,&st)!=0||st.st_size!=static_cast<off_t>(sizeof(Mailbox<T>))) { cleanup(); throw std::runtime_error("shm size mismatch"); }
  void* p=mmap(nullptr,sizeof(Mailbox<T>),PROT_READ|PROT_WRITE,MAP_SHARED,fd_,0);
  if(p==MAP_FAILED) { cleanup(); throw std::runtime_error("mmap failed"); }
  data_=static_cast<Mailbox<T>*>(p);
  if(create) new(p) Mailbox<T>();
 }
 PosixChannel(const PosixChannel&)=delete;
 PosixChannel& operator=(const PosixChannel&)=delete;
 ~PosixChannel(){ cleanup(); }
 Mailbox<T>& box() noexcept { return *data_; }
private:
 void cleanup() noexcept {
  if(data_) { munmap(data_,sizeof(Mailbox<T>)); data_=nullptr; }
  if(fd_>=0) { close(fd_); fd_=-1; if(owner_) shm_unlink(name_.c_str()); }
 }
};
}
