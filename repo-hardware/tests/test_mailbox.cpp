#include <gtest/gtest.h>
#include <thread>
#include "../simulation/Mailbox.hpp"
#include <robotcontracts/abi_rt_v1.h>
TEST(Mailbox, OwnershipPreventsOverwrite) {
 simulator::Mailbox<RtCommandV1> box; RtCommandV1 a{},b{}; a.seq=1;
 EXPECT_FALSE(box.TryRead(b)); ASSERT_TRUE(box.TryWrite(a));
 a.seq=2; EXPECT_FALSE(box.TryWrite(a)); ASSERT_TRUE(box.TryRead(b));
 EXPECT_EQ(b.seq,1u); ASSERT_TRUE(box.TryWrite(a)); ASSERT_TRUE(box.TryRead(b)); EXPECT_EQ(b.seq,2u);
}
TEST(Mailbox, Concurrent100000FramesNotTorn) {
 simulator::Mailbox<RtCommandV1> box;
 std::thread producer([&](){ for(uint32_t i=1;i<=100000;++i) {
  RtCommandV1 c{}; c.seq=i; for(auto& v:c.q)v=static_cast<double>(i);
  while(!box.TryWrite(c)) std::this_thread::yield();
 }});
 for(uint32_t i=1;i<=100000;++i) {
  RtCommandV1 c{}; while(!box.TryRead(c)) std::this_thread::yield();
  EXPECT_EQ(c.seq,i); for(auto v:c.q) EXPECT_EQ(v,static_cast<double>(i));
 }
 producer.join();
}
