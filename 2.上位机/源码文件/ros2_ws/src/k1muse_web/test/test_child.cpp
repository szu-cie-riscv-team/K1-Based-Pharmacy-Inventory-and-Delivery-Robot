#include "k1muse_web/child.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <thread>

TEST(OwnedLauncher, GracefulInterruptReachesWorkerOnce) {
  k1muse_web::Child launcher;
  launcher.start({"python3", "-u", "-c", R"PY(
import signal, subprocess, sys, time
worker = subprocess.Popen([sys.executable, '-u', '-c', '''
import signal, time
count = 0
def interrupted(sig, frame):
    global count
    count += 1
signal.signal(signal.SIGINT, interrupted)
print('ready', flush=True)
while count == 0: time.sleep(.01)
time.sleep(.1)
print('received:' + str(count), flush=True)
raise SystemExit(0 if count == 1 else 2)
'''])
signal.signal(signal.SIGINT, lambda sig, frame: worker.send_signal(signal.SIGINT))
raise SystemExit(worker.wait())
)PY"}, true);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (launcher.output.find("ready") == std::string::npos &&
         std::chrono::steady_clock::now() < deadline) {
    launcher.poll(); std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_NE(launcher.output.find("ready"), std::string::npos);
  launcher.signal(SIGINT);
  while (!launcher.poll() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  EXPECT_LE(launcher.pid, 0);
  EXPECT_EQ(launcher.exit_code, 0) << launcher.output;
  EXPECT_NE(launcher.output.find("received:1"), std::string::npos);
}

TEST(OwnedLauncher, AnonymousInputSupportsLargePayloadWithoutArgvExposure) {
  k1muse_web::Child child;
  const std::string payload(65536,'x');
  child.start({"python3","-c","import sys; data=sys.stdin.read(); print(len(data)); assert len(sys.argv)==1"},true,payload);
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
  while(!child.poll() && std::chrono::steady_clock::now()<deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  EXPECT_EQ(child.exit_code,0); EXPECT_EQ(child.output,"65536\n");
}

TEST(OwnedLauncher, AffinityChangesOnlyItsOwnedProcessTree) {
  cpu_set_t before; CPU_ZERO(&before);
  ASSERT_EQ(sched_getaffinity(0,sizeof(before),&before),0);
  for(int cpu=0;cpu<8;++cpu) ASSERT_TRUE(CPU_ISSET(cpu,&before));
  k1muse_web::Child launcher;
  launcher.start({"python3","-u","-c",R"PY(
import subprocess,sys,time
worker=subprocess.Popen([sys.executable,'-c','import time; time.sleep(15)'])
print(worker.pid,flush=True)
time.sleep(15)
)PY"},true);
  const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
  while(launcher.output.find('\n')==std::string::npos && std::chrono::steady_clock::now()<end) {
    launcher.drain();std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_NE(launcher.output.find('\n'),std::string::npos);
  const auto child=std::stoi(launcher.output);
  for(const bool computing:{false,true}) {
    launcher.affinity(computing);
    for(const auto pid:{launcher.pid,child}) {
      cpu_set_t actual;CPU_ZERO(&actual);
      ASSERT_EQ(sched_getaffinity(pid,sizeof(actual),&actual),0);
      for(int cpu=0;cpu<CPU_SETSIZE;++cpu)
        EXPECT_EQ(bool(CPU_ISSET(cpu,&actual)),cpu<8 && (computing || cpu>=4));
    }
  }
  cpu_set_t after;CPU_ZERO(&after);ASSERT_EQ(sched_getaffinity(0,sizeof(after),&after),0);
  EXPECT_TRUE(CPU_EQUAL(&before,&after));
  launcher.signal(SIGTERM);
  while(!launcher.poll() && std::chrono::steady_clock::now()<end)
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
}
