#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

namespace
{

constexpr std::uint8_t kSync = 0x55;
constexpr std::uint8_t kCommandSync = 0xAF;
constexpr std::uint8_t kImuId = 0x03;
constexpr std::uint8_t kReturnSetId = 0x08;
constexpr std::uint8_t kReadFlag = 0x80;
constexpr std::uint8_t kSixAxisOnly = 0x04;
constexpr std::size_t kPayloadSize = 12;
constexpr std::size_t kHeaderSize = 4;
constexpr std::size_t kFrameOverhead = kHeaderSize + 1;
constexpr double kGravity = 9.80665;
constexpr double kPi = 3.14159265358979323846;
constexpr double kCountsPerRange = 32768.0;

using Sample = std::array<std::int16_t, 6>;

speed_t baudConstant(std::int64_t baud)
{
  switch (baud) {
    case 2400: return B2400;
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::invalid_argument("unsupported baud_rate: " + std::to_string(baud));
  }
}

std::size_t knownReportLength(std::uint8_t id)
{
  switch (id) {
    case 0x01: return 6;  // Euler angles
    case 0x02:            // Quaternion
    case 0x06: return 8;  // Port state
    case kImuId: return kPayloadSize;
    default: return 0;
  }
}

std::uint8_t checksum(const std::uint8_t * bytes, std::size_t size)
{
  unsigned sum = 0;
  for (std::size_t index = 0; index < size; ++index) {
    sum += bytes[index];
  }
  return static_cast<std::uint8_t>(sum);
}

std::int16_t signedLittleEndian(const std::uint8_t * bytes)
{
  const int value = static_cast<int>(bytes[0]) | (static_cast<int>(bytes[1]) << 8);
  return static_cast<std::int16_t>(value < 0x8000 ? value : value - 0x10000);
}

}  // namespace

class ImuNode : public rclcpp::Node
{
public:
  ImuNode()
  : Node("imu_node")
  {
    rcl_interfaces::msg::ParameterDescriptor startup_parameter;
    startup_parameter.read_only = true;

    serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttyAMA3", startup_parameter);
    const auto baud = declare_parameter<std::int64_t>("baud_rate", 115200, startup_parameter);
    const auto expected_rate = declare_parameter("expected_rate", 200.0, startup_parameter);
    frame_id_ = declare_parameter<std::string>("frame_id", "imu_link", startup_parameter);
    const auto topic = declare_parameter<std::string>("topic_name", "/imu/data_raw", startup_parameter);
    const auto acc_range = declare_parameter("acc_range_g", 4.0, startup_parameter);
    const auto gyro_range = declare_parameter("gyro_range_dps", 2000.0, startup_parameter);

    if (serial_port_.empty() || frame_id_.empty() || topic.empty()) {
      throw std::invalid_argument("serial_port, frame_id and topic_name must be non-empty");
    }
    for (const auto value : {expected_rate, acc_range, gyro_range}) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("expected_rate and both ranges must be finite and positive");
      }
    }

    const auto speed = baudConstant(baud);
    period_ns_ = 1.0e9 / expected_rate;
    acceleration_scale_ = acc_range / kCountsPerRange * kGravity;
    gyro_scale_ = gyro_range / kCountsPerRange * kPi / 180.0;
    try {
      openSerial(speed);
      if (!configureReports()) {
        return;
      }
      publisher_ = create_publisher<sensor_msgs::msg::Imu>(topic, rclcpp::SensorDataQoS());
      RCLCPP_INFO(
        get_logger(), "Listening on %s at %lld baud (8N1), publishing to %s",
        serial_port_.c_str(), static_cast<long long>(baud), publisher_->get_topic_name());
      reader_ = std::thread(&ImuNode::readSerial, this);
    } catch (...) {
      closeSerial();
      throw;
    }
  }

  ~ImuNode() override
  {
    running_ = false;
    if (reader_.joinable()) {
      reader_.join();
    }
    closeSerial();
  }

  bool serialFailed() const {return serial_failed_.load();}

private:
  void openSerial(speed_t speed)
  {
    fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      throw std::system_error(errno, std::generic_category(), "open " + serial_port_);
    }
    if (::flock(fd_, LOCK_EX | LOCK_NB) < 0) {
      throw std::system_error(errno, std::generic_category(), "lock " + serial_port_);
    }
    if (::tcgetattr(fd_, &original_termios_) < 0) {
      throw std::system_error(errno, std::generic_category(), "tcgetattr " + serial_port_);
    }

    termios options = original_termios_;
    ::cfmakeraw(&options);
    options.c_iflag &= ~(IXON | IXOFF | IXANY | INPCK | IGNPAR);
    options.c_cflag &= ~(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS);
    options.c_cflag |= CS8 | CLOCAL | CREAD;
    options.c_cc[VMIN] = 1;
    options.c_cc[VTIME] = 0;
    if (::cfsetispeed(&options, speed) < 0 || ::cfsetospeed(&options, speed) < 0 ||
      ::tcsetattr(fd_, TCSANOW, &options) < 0)
    {
      throw std::system_error(errno, std::generic_category(), "configure " + serial_port_);
    }
    restore_termios_ = true;
  }

  void closeSerial() noexcept
  {
    if (fd_ >= 0) {
      if (restore_termios_) {
        ::tcsetattr(fd_, TCSANOW, &original_termios_);
      }
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool waitForSerial(short events, int timeout_ms)
  {
    pollfd port{fd_, events, 0};
    const int ready = ::poll(&port, 1, timeout_ms);
    if (ready < 0 && errno != EINTR) {
      throw std::system_error(errno, std::generic_category(), "poll " + serial_port_);
    }
    if (ready <= 0) {
      return false;
    }
    if (port.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      throw std::runtime_error("serial port disconnected or reported an I/O error");
    }
    return (port.revents & events) != 0;
  }

  std::size_t readBytes(std::uint8_t * bytes, std::size_t capacity)
  {
    const auto count = ::read(fd_, bytes, capacity);
    if (count < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
        return 0;
      }
      throw std::system_error(errno, std::generic_category(), "read " + serial_port_);
    }
    if (count == 0) {
      throw std::runtime_error("serial port reached end of stream");
    }
    return static_cast<std::size_t>(count);
  }

  void sendReportCommand(std::uint8_t id, std::uint8_t value)
  {
    std::array<std::uint8_t, 6> command{kSync, kCommandSync, id, 1, value, 0};
    command.back() = checksum(command.data(), command.size() - 1);
    const auto context = get_node_base_interface()->get_context();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    std::size_t sent = 0;
    while (sent < command.size() && rclcpp::ok(context)) {
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("timed out sending the IMU RETURNSET command");
      }
      if (!waitForSerial(POLLOUT, 50)) {
        continue;
      }

      const auto count = ::write(fd_, command.data() + sent, command.size() - sent);
      if (count >= 0) {
        sent += static_cast<std::size_t>(count);
      } else if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
        throw std::system_error(errno, std::generic_category(), "write " + serial_port_);
      }
    }
  }

  std::optional<std::uint8_t> readReportMask(bool verify_six_axis = false)
  {
    const auto context = get_node_base_interface()->get_context();
    std::array<std::uint8_t, 4096> bytes{};
    std::optional<std::uint8_t> last_mask;
    for (int attempt = 0; attempt < 3 && rclcpp::ok(context); ++attempt) {
      sendReportCommand(kReturnSetId | kReadFlag, 0);
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1250);
      while (rclcpp::ok(context) && std::chrono::steady_clock::now() < deadline) {
        if (!waitForSerial(POLLIN, 50)) {
          continue;
        }
        const auto count = readBytes(bytes.data(), bytes.size());
        if (count == 0) {
          continue;
        }
        buffer_.insert(buffer_.end(), bytes.data(), bytes.data() + count);
        if (const auto mask = parseFrames(nullptr)) {
          last_mask = mask;
          if (!verify_six_axis || *mask == kSixAxisOnly) {
            return mask;
          }
          break;
        }
      }
      buffer_.clear();
    }
    return last_mask;
  }

  bool configureReports()
  {
    const auto context = get_node_base_interface()->get_context();
    auto mask = readReportMask();
    if (!rclcpp::ok(context)) {
      return false;
    }
    if (!mask) {
      throw std::runtime_error(
              serial_port_ + ": no valid RETURNSET reply; check both UART directions and baud rate");
    }

    if (*mask != kSixAxisOnly) {
      sendReportCommand(kReturnSetId, kSixAxisOnly);
      mask = readReportMask(true);
      if (!rclcpp::ok(context)) {
        return false;
      }
      if (!mask || *mask != kSixAxisOnly) {
        throw std::runtime_error(serial_port_ + ": could not verify six-axis mode (RETURNSET 0x04)");
      }
      RCLCPP_INFO(get_logger(), "Configured and verified six-axis reporting (RETURNSET 0x04)");
    } else {
      RCLCPP_INFO(get_logger(), "Verified six-axis reporting (RETURNSET 0x04)");
    }
    buffer_.clear();
    return true;
  }

  void readSerial()
  {
    const auto context = get_node_base_interface()->get_context();
    try {
      std::array<std::uint8_t, 4096> bytes{};
      std::vector<Sample> samples;
      samples.reserve(bytes.size() / (kPayloadSize + kFrameOverhead) + 1);
      rclcpp::Time received{0, 0, get_clock()->get_clock_type()};
      auto last_activity = std::chrono::steady_clock::now();

      // A finite poll timeout lets shutdown join the reader even when the line is idle.
      while (running_ && rclcpp::ok(context)) {
        if (!waitForSerial(POLLIN, 100)) {
          if (!buffer_.empty() && std::chrono::steady_clock::now() - last_activity >=
            std::chrono::milliseconds(300))
          {
            // A damaged length byte can hide a valid frame until the line goes idle.
            samples.clear();
            parseFrames(&samples, true);
            buffer_.clear();
            publishSamples(samples, received);
          }
          continue;
        }

        samples.clear();
        // Drain bytes already queued by the kernel as one timestamp batch.
        while (running_ && rclcpp::ok(context)) {
          const auto count = readBytes(bytes.data(), bytes.size());
          if (count == 0) {
            break;
          }
          received = get_clock()->now();
          last_activity = std::chrono::steady_clock::now();
          buffer_.insert(buffer_.end(), bytes.data(), bytes.data() + count);
          parseFrames(&samples);
        }
        publishSamples(samples, received);
      }
    } catch (const std::exception & error) {
      if (running_ && rclcpp::ok(context)) {
        serial_failed_ = true;
        RCLCPP_ERROR(get_logger(), "%s: %s", serial_port_.c_str(), error.what());
        rclcpp::shutdown(context);
      }
    }
  }

  // During startup, discard streamed samples and return a checksum-verified register reply.
  std::optional<std::uint8_t> parseFrames(
    std::vector<Sample> * samples, bool discard_incomplete = false)
  {
    std::size_t offset = 0;
    std::optional<std::uint8_t> report_mask;
    while (buffer_.size() - offset >= 2) {
      const auto * frame = buffer_.data() + offset;
      if (frame[0] != kSync || (frame[1] != kSync && frame[1] != kCommandSync)) {
        ++offset;
        continue;
      }
      if (buffer_.size() - offset < kHeaderSize) {
        break;
      }

      const bool is_report = frame[1] == kSync;
      const auto expected_size = is_report ? knownReportLength(frame[2]) : 0;
      const std::size_t payload_size = frame[3];
      if (expected_size != 0 && payload_size != expected_size) {
        ++offset;
        continue;
      }
      const auto frame_size = payload_size + kFrameOverhead;
      if (buffer_.size() - offset < frame_size) {
        if (!discard_incomplete) {
          break;
        }
        ++offset;
        continue;
      }

      if (checksum(frame, frame_size - 1) != frame[frame_size - 1]) {
        // Slide by one byte so an overlapping header remains eligible.
        ++offset;
        continue;
      }

      if (!is_report && frame[2] == kReturnSetId && payload_size == 1) {
        report_mask = frame[kHeaderSize];
      } else if (samples && is_report && frame[2] == kImuId) {
        Sample sample{};
        for (std::size_t axis = 0; axis < sample.size(); ++axis) {
          sample[axis] = signedLittleEndian(frame + kHeaderSize + 2 * axis);
        }
        samples->push_back(sample);
      }
      offset += frame_size;
    }

    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(offset));
    return report_mask;
  }

  void publishSamples(const std::vector<Sample> & samples, const rclcpp::Time & received)
  {
    const auto latest = received.nanoseconds();
    if (last_read_ns_ && latest < *last_read_ns_) {
      // Reset the timestamp anchor across a jump in the ROS clock.
      last_sample_ns_.reset();
    }
    last_read_ns_ = latest;
    if (samples.empty()) {
      return;
    }

    const auto count = static_cast<std::int64_t>(samples.size());
    std::int64_t step = 0;
    if (count > 1) {
      // Backdate a burst by at most one nominal period per sample. Compress the
      // spacing if it would overlap the preceding batch or cross time zero.
      const auto max_step = last_sample_ns_ ?
        (latest - *last_sample_ns_) / count : latest / (count - 1);
      step = period_ns_ >= static_cast<double>(max_step) ?
        max_step : static_cast<std::int64_t>(period_ns_);
    }

    sensor_msgs::msg::Imu message;
    message.header.frame_id = frame_id_;
    message.orientation_covariance[0] = -1.0;
    for (std::int64_t index = 0; index < count; ++index) {
      const auto stamp = latest - (count - 1 - index) * step;
      message.header.stamp = rclcpp::Time(stamp, received.get_clock_type());
      const auto & sample = samples[static_cast<std::size_t>(index)];
      message.linear_acceleration.x = sample[0] * acceleration_scale_;
      message.linear_acceleration.y = sample[1] * acceleration_scale_;
      message.linear_acceleration.z = sample[2] * acceleration_scale_;
      message.angular_velocity.x = sample[3] * gyro_scale_;
      message.angular_velocity.y = sample[4] * gyro_scale_;
      message.angular_velocity.z = sample[5] * gyro_scale_;
      publisher_->publish(message);
    }
    last_sample_ns_ = latest;
  }

  std::string serial_port_;
  std::string frame_id_;
  double acceleration_scale_{};
  double gyro_scale_{};
  double period_ns_{};
  int fd_{-1};
  termios original_termios_{};
  bool restore_termios_{false};
  std::atomic<bool> running_{true};
  std::atomic<bool> serial_failed_{false};
  std::thread reader_;
  std::vector<std::uint8_t> buffer_;
  std::optional<std::int64_t> last_read_ns_;
  std::optional<std::int64_t> last_sample_ns_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    const auto node = std::make_shared<ImuNode>();
    if (rclcpp::ok()) {
      rclcpp::spin(node);
    }
    status = node->serialFailed() ? 1 : 0;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("imu_node"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
