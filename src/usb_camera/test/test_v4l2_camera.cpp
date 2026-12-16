// Copyright 2026 karmueo
/**
 * @file test_v4l2_camera.cpp
 * @brief 模拟内核队列验证时间映射、采集恢复、退出及资源释放。
 */
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <linux/videodev2.h>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "usb_camera/capture_clock.hpp"
#include "usb_camera/v4l2_camera.hpp"

namespace
{
using usb_camera::CameraConfiguration;
using usb_camera::V4l2Camera;
using usb_camera::V4l2Io;
using namespace std::chrono_literals;

// mmap 缓冲区在 JPEG 之后有填充，驱动通过 bytesused 指出实际帧长度。
constexpr std::array<uint8_t, 8> kJpeg{{0xff, 0xd8, 0x42, 0x7f, 0x00, 0x80, 0xff, 0xd9}};

struct Event
{
  short revents{POLLIN};
  int dequeue_errno{0};
  uint32_t flags{0};
  int queue_errno{0};
};

/** @brief 在采集线程提供预设事件，计数可由测试线程安全观察。 */
class FakeV4l2Io : public V4l2Io
{
public:
  std::vector<Event> events;
  bool repeat_last{false};
  int fail_open_number{0};
  int fail_stream_on_number{0};
  uint32_t capabilities{V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING};
  uint32_t negotiated_width{0};
  uint32_t negotiated_height{0};
  uint32_t negotiated_pixelformat{0};
  bool override_timeperframe{false};
  uint32_t frame_numerator{1};
  uint32_t frame_denominator{30};
  uint32_t granted_buffers{0};
  int fail_mmap_number{0};
  std::atomic<int> opens{0}, closes{0}, maps{0}, unmaps{0};
  std::atomic<int> stream_ons{0}, stream_offs{0}, frame_queues{0};
  std::array<uint8_t, 16> jpeg{};
  // 在 stop/join 后检查调用顺序。
  std::vector<std::string> operations;

  int open_device(const std::string &) override
  {
    operations.push_back("open");
    const int number = ++opens;
    if (number == fail_open_number) {errno = EBUSY; return -1;}
    return number;
  }
  int control(int, unsigned long request, void * argument) override
  {
    switch (request) {
      case VIDIOC_QUERYCAP:
        static_cast<v4l2_capability *>(argument)->capabilities = capabilities;
        break;
      case VIDIOC_S_FMT: {
        auto * format = static_cast<v4l2_format *>(argument);
        if (negotiated_width != 0U) {format->fmt.pix.width = negotiated_width;}
        if (negotiated_height != 0U) {format->fmt.pix.height = negotiated_height;}
        if (negotiated_pixelformat != 0U) {format->fmt.pix.pixelformat = negotiated_pixelformat;}
        break;
      }
      case VIDIOC_S_PARM:
        if (override_timeperframe) {
          auto * parm = static_cast<v4l2_streamparm *>(argument);
          parm->parm.capture.timeperframe.numerator = frame_numerator;
          parm->parm.capture.timeperframe.denominator = frame_denominator;
        }
        break;
      case VIDIOC_REQBUFS:
        if (granted_buffers != 0U) {
          static_cast<v4l2_requestbuffers *>(argument)->count = granted_buffers;
        }
        break;
      case VIDIOC_QUERYBUF:
        static_cast<v4l2_buffer *>(argument)->length = jpeg.size();
        break;
      case VIDIOC_STREAMON:
        operations.push_back("stream_on");
        ++stream_ons;
        if (opens == fail_stream_on_number) {errno = EIO; return -1;}
        break;
      case VIDIOC_STREAMOFF:
        operations.push_back("stream_off");
        ++stream_offs;
        break;
      case VIDIOC_DQBUF: {
        if (current_.dequeue_errno != 0) {errno = current_.dequeue_errno; return -1;}
        auto * buffer = static_cast<v4l2_buffer *>(argument);
        buffer->index = 0;
        buffer->bytesused = kJpeg.size();
        buffer->flags = current_.flags;
        buffer->timestamp = {2, 123456};  // 便于检查内核微秒值是否传到回调。
        break;
      }
      case VIDIOC_QBUF:
        if (static_cast<v4l2_buffer *>(argument)->bytesused != 0) {
          ++frame_queues;
          if (current_.queue_errno != 0) {errno = current_.queue_errno; return -1;}
        }
        break;
      default:
        errno = EINVAL;
        return -1;
    }
    return 0;
  }
  int wait(pollfd * descriptor, int) override
  {
    if (next_ < events.size()) {current_ = events[next_++];}
    else if (repeat_last && !events.empty()) {current_ = events.back();}
    else {std::this_thread::sleep_for(1ms); return 0;}
    descriptor->revents = current_.revents;
    return 1;
  }
  void * map_buffer(int, size_t, off_t) override
  {
    operations.push_back("map");
    const int number = ++maps;
    if (number == fail_mmap_number) {errno = ENOMEM; return MAP_FAILED;}
    jpeg.fill(0xee);
    std::copy(kJpeg.begin(), kJpeg.end(), jpeg.begin());
    return jpeg.data();
  }
  int unmap_buffer(void *, size_t) override
  {
    operations.push_back("unmap");
    ++unmaps;
    return 0;
  }
  int close_device(int) override
  {
    operations.push_back("close");
    ++closes;
    return 0;
  }
private:
  size_t next_{0};
  Event current_;
};

struct Frames
{
  std::atomic<int> count{0};
  std::atomic<bool> valid{true};
  /** @brief 核对出队回调中的原始时间、有效字节数和图像数据。 */
  static void receive(const uint8_t * data, const v4l2_buffer & buffer, void * context)
  {
    auto & frames = *static_cast<Frames *>(context);
    if (buffer.timestamp.tv_sec != 2 || buffer.timestamp.tv_usec != 123456 ||
      buffer.bytesused != kJpeg.size() || !std::equal(kJpeg.begin(), kJpeg.end(), data))
    {
      frames.valid = false;
    }
    ++frames.count;
  }
};

CameraConfiguration config(double timeout = 5.0)
{
  CameraConfiguration result;
  // FakeV4l2Io 接管所有设备访问。
  result.video_device = "/dev/null";
  result.frame_timeout_seconds = timeout;
  return result;
}

template<typename Predicate>
bool wait_until(Predicate predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!predicate() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  return predicate();
}

/** @brief 不同出队延迟下，两台相机的相同内核时间映射到同一 ROS 时刻。 */
TEST(CaptureClock, RemovesDequeueDelay)
{
  v4l2_buffer buffer{};  // 同一采集时刻。
  buffer.flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
  buffer.timestamp = {2, 123456};
  usb_camera::CaptureClock wrist, workspace;  // 两路独立时钟状态。
  const auto a = wrist.map(buffer, 2'130'000'000, 102'130'000'000);  // 短延迟。
  const auto b = workspace.map(buffer, 2'190'000'000, 102'190'000'000);  // 长延迟。
  EXPECT_TRUE(a.valid && b.valid);
  EXPECT_EQ(a.source, a.SOURCE_EOF);
  EXPECT_EQ(a.stamp, b.stamp);
  EXPECT_EQ(a.stamp.sec, 102);
  EXPECT_EQ(a.stamp.nanosec, 123456000u);
}

/** @brief 无效时钟、非法取戳位置、时间跳变均不回退到当前时间，恢复后可继续。 */
TEST(CaptureClock, RejectsBadTimestampsAndRecovers)
{
  usb_camera::CaptureClock clock;  // 同一设备连续取帧。
  v4l2_buffer buffer{};  // 预设错误时间及标志。
  const auto read = [&]() {return clock.map(buffer, 4'000'000'000, 104'000'000'000);};  // 出队时刻。
  buffer.timestamp = {1, 0};
  EXPECT_FALSE(read().valid);
  buffer.flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
  EXPECT_FALSE(read().valid);
  buffer.flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_MASK;
  EXPECT_FALSE(read().valid);
  buffer.flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
  for (auto time : {timeval{0, 0}, timeval{4, 1}, timeval{1, -1}, timeval{1, 1000000}}) {
    buffer.timestamp = time;
    const auto invalid = read();  // 无效时没有备用采集时间。
    EXPECT_FALSE(invalid.valid);
    EXPECT_EQ(invalid.stamp.sec, 0);
    EXPECT_FALSE(invalid.reason.empty());
  }
  buffer.timestamp = {2, 0};
  ASSERT_TRUE(read().valid);
  EXPECT_FALSE(read().valid);
  buffer.timestamp = {1, 0};
  EXPECT_FALSE(read().valid);
  buffer.timestamp = {3, 0};
  EXPECT_FALSE(clock.map(buffer, 4'000'000'000, 102'000'000'000).valid);
  buffer.flags |= V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
  EXPECT_FALSE(read().valid);
  buffer.timestamp.tv_usec = 10;
  const auto recovered = read();  // 新取戳位置稳定后的首个有效时间。
  EXPECT_TRUE(recovered.valid);
  EXPECT_EQ(recovered.source, recovered.SOURCE_SOE);
}

TEST(V4l2Capture, RestartsPollErrorAndReleasesOldMappingsBeforeReopen)
{
  auto io = std::make_shared<FakeV4l2Io>();
  io->events = {{POLLERR}, {POLLIN}};
  Frames frames;
  std::vector<std::string> warnings;
  V4l2Camera camera(config(), Frames::receive, &frames,
    [&](const std::string & message) {warnings.push_back(message);}, io);
  ASSERT_TRUE(wait_until([&]() {return frames.count == 1 || camera.failed();}));
  camera.stop();
  EXPECT_FALSE(camera.failed()) << camera.error_message();
  EXPECT_TRUE(frames.valid);
  EXPECT_EQ(frames.count, 1);
  EXPECT_EQ(camera.recovery_count(), 1U);
  EXPECT_EQ(io->opens, 2);
  EXPECT_EQ(io->closes, 2);
  EXPECT_EQ(io->maps, 8);
  EXPECT_EQ(io->unmaps, 8);
  EXPECT_EQ(io->stream_offs, 2);
  const std::vector<std::string> expected{
    "open", "map", "map", "map", "map", "stream_on",
    "stream_off", "unmap", "unmap", "unmap", "unmap", "close",
    "open", "map", "map", "map", "map", "stream_on",
    "stream_off", "unmap", "unmap", "unmap", "unmap", "close"};
  EXPECT_EQ(io->operations, expected);
  ASSERT_EQ(warnings.size(), 2U);
  EXPECT_NE(warnings[0].find("revents=0x8 POLLERR"), std::string::npos);
  EXPECT_NE(warnings[1].find("valid frame received"), std::string::npos);
  camera.stop();
  EXPECT_EQ(io->closes, 2);
}

TEST(V4l2Capture, DequeuesReadableBufferEvenWithPollError)
{
  auto io = std::make_shared<FakeV4l2Io>();
  io->events = {{POLLIN | POLLERR}, {POLLIN, EAGAIN},
    {POLLIN, 0, V4L2_BUF_FLAG_ERROR}, {POLLIN}};
  Frames frames;
  V4l2Camera camera(config(), Frames::receive, &frames, {}, io);
  ASSERT_TRUE(wait_until([&]() {return frames.count == 2 || camera.failed();}));
  camera.stop();
  EXPECT_FALSE(camera.failed()) << camera.error_message();
  EXPECT_EQ(frames.count, 2);
  EXPECT_EQ(camera.invalid_count(), 1U);
  EXPECT_EQ(io->frame_queues, 3);
  EXPECT_EQ(io->opens, 1);
}

TEST(V4l2Capture, RebuildsQueueAfterDequeueEioWithoutRequeuingUnknownBuffer)
{
  auto io = std::make_shared<FakeV4l2Io>();
  io->events = {{POLLIN, EIO}, {POLLIN}};
  Frames frames;
  V4l2Camera camera(config(), Frames::receive, &frames, {}, io);
  ASSERT_TRUE(wait_until([&]() {return frames.count == 1 || camera.failed();}));
  camera.stop();
  EXPECT_FALSE(camera.failed()) << camera.error_message();
  EXPECT_EQ(frames.count, 1);
  EXPECT_EQ(io->frame_queues, 1);
  EXPECT_EQ(camera.recovery_count(), 1U);
}

TEST(V4l2Capture, RestartsAfterQueueEioAndPollErrorWithEmptyQueue)
{
  auto io = std::make_shared<FakeV4l2Io>();
  io->events = {{POLLIN, 0, 0, EIO}, {POLLIN | POLLERR, EAGAIN}, {POLLIN}};
  Frames frames;
  V4l2Camera camera(config(), Frames::receive, &frames, {}, io);
  ASSERT_TRUE(wait_until([&]() {return frames.count == 2 || camera.failed();}));
  camera.stop();
  EXPECT_FALSE(camera.failed()) << camera.error_message();
  EXPECT_EQ(frames.count, 2);
  EXPECT_EQ(camera.recovery_count(), 2U);
}

TEST(V4l2Capture, BoundsConsecutiveRestartsWithoutValidFrame)
{
  auto io = std::make_shared<FakeV4l2Io>();
  io->events = {{POLLERR}};
  io->repeat_last = true;
  Frames frames;
  V4l2Camera camera(config(), Frames::receive, &frames, {}, io);
  ASSERT_TRUE(wait_until([&]() {return camera.failed();}));
  camera.stop();
  EXPECT_EQ(camera.recovery_count(), 3U);
  EXPECT_EQ(io->opens, 4);
  EXPECT_EQ(io->closes, 4);
  EXPECT_EQ(io->maps, io->unmaps);
  EXPECT_NE(camera.error_message().find("restart limit exhausted"), std::string::npos);
}

TEST(V4l2Capture, ValidFramesResetConsecutiveRestartBudget)
{
  auto io = std::make_shared<FakeV4l2Io>();
  io->events = {{POLLERR}, {POLLIN}, {POLLERR}, {POLLIN},
    {POLLERR}, {POLLIN}, {POLLERR}, {POLLIN}};
  Frames frames;
  V4l2Camera camera(config(), Frames::receive, &frames, {}, io);
  ASSERT_TRUE(wait_until([&]() {return frames.count == 4 || camera.failed();}));
  camera.stop();
  EXPECT_FALSE(camera.failed()) << camera.error_message();
  EXPECT_EQ(frames.count, 4);
  EXPECT_EQ(camera.recovery_count(), 4U);
}

TEST(V4l2Capture, HangupAndInvalidDescriptorFailWithoutRestart)
{
  for (const short event : {POLLHUP, POLLNVAL, POLLHUP | POLLIN | POLLERR}) {
    auto io = std::make_shared<FakeV4l2Io>();
    io->events = {{event}};
    Frames frames;
    V4l2Camera camera(config(), Frames::receive, &frames, {}, io);
    ASSERT_TRUE(wait_until([&]() {return camera.failed();}));
    camera.stop();
    EXPECT_EQ(io->opens, 1);
    EXPECT_EQ(frames.count, 0);
    EXPECT_NE(camera.error_message().find("revents=0x"), std::string::npos);
  }
}

TEST(V4l2Capture, DequeueDeviceRemovalFailsWithoutRestart)
{
  auto io = std::make_shared<FakeV4l2Io>();
  io->events = {{POLLIN, ENODEV}};
  Frames frames;
  V4l2Camera camera(config(), Frames::receive, &frames, {}, io);
  ASSERT_TRUE(wait_until([&]() {return camera.failed();}));
  camera.stop();
  EXPECT_EQ(io->opens, 1);
  EXPECT_NE(camera.error_message().find("VIDIOC_DQBUF"), std::string::npos);
  EXPECT_NE(camera.error_message().find("errno=19"), std::string::npos);
}

TEST(V4l2Capture, RestartFailurePreservesOriginalErrorAndReleasesPartialResources)
{
  for (const bool fail_open : {true, false}) {
    auto io = std::make_shared<FakeV4l2Io>();
    io->events = {{POLLERR}};
    if (fail_open) {io->fail_open_number = 2;} else {io->fail_stream_on_number = 2;}
    Frames frames;
    V4l2Camera camera(config(), Frames::receive, &frames, {}, io);
    ASSERT_TRUE(wait_until([&]() {return camera.failed();}));
    camera.stop();
    EXPECT_EQ(io->opens, 2);
    EXPECT_EQ(io->closes, fail_open ? 1 : 2);
    EXPECT_EQ(io->maps, io->unmaps);
    EXPECT_NE(camera.error_message().find("POLLERR"), std::string::npos);
    EXPECT_NE(camera.error_message().find("capture restart failed"), std::string::npos);
  }
}

TEST(V4l2Capture, StopDuringRecoveryDoesNotReopenOrReportFailure)
{
  auto io = std::make_shared<FakeV4l2Io>();
  io->events = {{POLLERR}};
  Frames frames;
  std::atomic<bool> recovering{false};
  V4l2Camera camera(config(), Frames::receive, &frames,
    [&](const std::string &) {recovering = true;}, io);
  ASSERT_TRUE(wait_until([&]() {return recovering.load();}));
  camera.stop();
  EXPECT_FALSE(camera.failed());
  EXPECT_EQ(io->opens, 1);
  EXPECT_EQ(io->closes, 1);
  EXPECT_EQ(io->maps, io->unmaps);
}

TEST(V4l2Capture, RecoveryDoesNotExtendFrameTimeout)
{
  auto io = std::make_shared<FakeV4l2Io>();
  io->events = {{POLLERR}};
  io->repeat_last = true;
  Frames frames;
  V4l2Camera camera(config(0.15), Frames::receive, &frames, {}, io);
  ASSERT_TRUE(wait_until([&]() {return camera.failed();}));
  camera.stop();
  EXPECT_EQ(camera.recovery_count(), 1U);
  EXPECT_NE(camera.error_message().find("no valid V4L2 camera frame"), std::string::npos);
}

TEST(V4l2Capture, IdleCaptureStillTimesOut)
{
  auto io = std::make_shared<FakeV4l2Io>();
  Frames frames;
  V4l2Camera camera(config(0.02), Frames::receive, &frames, {}, io);
  ASSERT_TRUE(wait_until([&]() {return camera.failed();}));
  camera.stop();
  EXPECT_EQ(io->opens, 1);
  EXPECT_NE(camera.error_message().find("no valid V4L2 camera frame"), std::string::npos);
}

TEST(V4l2Capture, RejectsDeviceWithoutCaptureOrStreamingCapabilities)
{
  for (const uint32_t caps : {uint32_t{V4L2_CAP_STREAMING}, uint32_t{V4L2_CAP_VIDEO_CAPTURE}}) {
    auto io = std::make_shared<FakeV4l2Io>();
    io->capabilities = caps;
    Frames frames;
    EXPECT_THROW(
      V4l2Camera(config(), Frames::receive, &frames, {}, io),
      std::runtime_error);
    EXPECT_EQ(io->opens, 1);
    EXPECT_EQ(io->closes, 1);
  }
}

TEST(V4l2Capture, RejectsDriverOverridingDimensionsOrPixelFormat)
{
  {
    auto io = std::make_shared<FakeV4l2Io>();
    io->negotiated_width = 1280;
    Frames frames;
    EXPECT_THROW(
      V4l2Camera(config(), Frames::receive, &frames, {}, io),
      std::runtime_error);
    EXPECT_EQ(io->closes, 1);
  }
  {
    auto io = std::make_shared<FakeV4l2Io>();
    io->negotiated_pixelformat = V4L2_PIX_FMT_YUYV;
    Frames frames;
    EXPECT_THROW(
      V4l2Camera(config(), Frames::receive, &frames, {}, io),
      std::runtime_error);
    EXPECT_EQ(io->closes, 1);
  }
}

TEST(V4l2Capture, RejectsDriverOverridingFrameRateOrZeroNumerator)
{
  for (const auto & [num, den] : std::array<std::pair<uint32_t, uint32_t>, 2>{{{1, 15}, {0, 30}}}) {
    auto io = std::make_shared<FakeV4l2Io>();
    io->override_timeperframe = true;
    io->frame_numerator = num;
    io->frame_denominator = den;
    Frames frames;
    EXPECT_THROW(
      V4l2Camera(config(), Frames::receive, &frames, {}, io),
      std::runtime_error);
    EXPECT_EQ(io->closes, 1);
  }
}

TEST(V4l2Capture, RejectsTooFewBuffersAndCleansUpOnMmapFailure)
{
  {
    auto io = std::make_shared<FakeV4l2Io>();
    io->granted_buffers = 1;
    Frames frames;
    EXPECT_THROW(
      V4l2Camera(config(), Frames::receive, &frames, {}, io),
      std::runtime_error);
    EXPECT_EQ(io->closes, 1);
    EXPECT_EQ(io->maps, 0);
  }
  {
    auto io = std::make_shared<FakeV4l2Io>();
    io->fail_mmap_number = 3;
    Frames frames;
    EXPECT_THROW(
      V4l2Camera(config(), Frames::receive, &frames, {}, io),
      std::runtime_error);
    EXPECT_EQ(io->maps, 3);
    EXPECT_EQ(io->unmaps, 2);
    EXPECT_EQ(io->closes, 1);
  }
}
}  // namespace
