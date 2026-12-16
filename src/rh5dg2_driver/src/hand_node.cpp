#include "rh5dg2_driver/core.hpp"
#include "rh5dg2_driver/registers.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <rh5dg2_interfaces/msg/hand_command.hpp>
#include <rh5dg2_interfaces/msg/joint_command.hpp>
#include <rh5dg2_interfaces/msg/joint_feedback.hpp>
#include <rh5dg2_interfaces/msg/command_result.hpp>
#include <rh5dg2_interfaces/msg/hand_state.hpp>
#include <rh5dg2_interfaces/msg/touch_state.hpp>
#include <rh5dg2_interfaces/srv/set_values.hpp>
#include <rh5dg2_interfaces/srv/get_state.hpp>
#include <rh5dg2_interfaces/srv/set_enabled.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace rh5dg2 {
using Steady = std::chrono::steady_clock;
using State = rh5dg2_interfaces::msg::HandState;
using Touch = rh5dg2_interfaces::msg::TouchState;
using Command = rh5dg2_interfaces::msg::HandCommand;
using JointCommand = rh5dg2_interfaces::msg::JointCommand;
using Feedback = rh5dg2_interfaces::msg::JointFeedback;
using Result = rh5dg2_interfaces::msg::CommandResult;
using SetValues = rh5dg2_interfaces::srv::SetValues;
using GetState = rh5dg2_interfaces::srv::GetState;
using SetEnabled = rh5dg2_interfaces::srv::SetEnabled;
using Trigger = std_srvs::srv::Trigger;

class HandNode : public rclcpp::Node {
 public:
  HandNode() : Node("driver") {
    const auto side = parameter<std::string>("side", "left");
    if (side != "left" && side != "right") throw std::invalid_argument("side must be left or right");
    SerialConfig serial;
    serial.port = parameter<std::string>("port", "/dev/rh5dg2_" + side);
    serial.baudrate = integer_parameter("baudrate", 115200, 9600, 921600);
    serial.hand_id = integer_parameter("hand_id", 1, 1, 254);
    serial.timeout_ms = integer_parameter("serial_timeout_ms", 40, 1, 1000);
    serial.angle_write_ack = integer_parameter("angle_write_ack", 1, 0, 255);
    serial.stop_write_ack = integer_parameter("stop_write_ack", 1, 0, 255);
    serial.single_angle_write_ack = integer_parameter("single_angle_write_ack", 1, 0, 255);
    serial.speed_write_ack = integer_parameter("speed_write_ack", 1, 0, 255);
    read_mode_ = parameter<std::string>("serial_read_mode", "auto");
    if (read_mode_ != "auto" && read_mode_ != "block" && read_mode_ != "single")
      throw std::invalid_argument("serial_read_mode must be auto, block or single");
    // auto stays per-register until block replies are verified on this link.
    serial.single_register_reads = read_mode_ != "block";
    block_reads_ = read_mode_ == "block";
    startup_enable_ = parameter<bool>("enable_write", true);
    command_max_age_ = parameter<double>("command_max_age_sec", 0.5);
    // 0 = auto: 1 feedback group read between commands in block mode, 4 single
    // register reads in per-register mode (where one read is only one word).
    configured_feedback_per_command_ = integer_parameter("feedback_words_per_command", 0, 0, 34);
    feedback_words_per_command_ = configured_feedback_per_command_ ? configured_feedback_per_command_ : 4;
    if (!std::isfinite(command_max_age_) || command_max_age_ <= 0)
      throw std::invalid_argument("command_max_age_sec must be positive and finite");
    const double slow = rate("slow_rate", 1.0);
    rates_ = {rate("angle_rate", 30.0), rate("force_rate", 5.0, true),
              rate("current_rate", 5.0, true), slow, slow, slow, rate("touch_rate", 30.0, true)};
    configured_rates_ = rates_;
    const double state_rate = rate("state_rate", 20.0);
    state_.joint_names = joint_names(side);
    state_.force_sensor_present.fill(true);
    std::fill(state_.force_sensor_present.begin() + 6, state_.force_sensor_present.begin() + 10, false);
    state_.header.frame_id = touch_.header.frame_id = side + "_hand_base";
    configure_joint_states();
    device_ = std::make_unique<SerialDevice>(serial);
    try {
      device_->connect();
    } catch (const std::exception &e) {
      throw std::runtime_error("Cannot connect to hand serial port '" + serial.port + "': " + e.what());
    }

    state_pub_ = create_publisher<State>("state", 5);
    touch_pub_ = create_publisher<Touch>("touch", rclcpp::SensorDataQoS());
    result_pub_ = create_publisher<Result>("command_result", 10);
    const std::array<const char *, 6> feedback_topics{
        "angle_actual", "force_actual", "current_actual", "temperature", "motor_status", "error_code"};
    for (size_t i = 0; i < feedback_topics.size(); ++i)
      feedback_pubs_[i] = create_publisher<Feedback>(feedback_topics[i], rclcpp::QoS(1).transient_local());
    command_sub_ = create_subscription<Command>("command", rclcpp::QoS(1),
        [this](Command::ConstSharedPtr msg) { queue_command(msg->kind, *msg); });
    const std::array<const char *, 5> command_topics{
        "angle_set", "speed_set", "force_set", "current_limit_set", "mode_set"};
    for (size_t i = 0; i < command_topics.size(); ++i)
      joint_command_subs_[i] = create_subscription<JointCommand>(command_topics[i], rclcpp::QoS(1),
          [this, i](JointCommand::ConstSharedPtr msg) { queue_command(static_cast<uint8_t>(i), *msg); });
    set_srv_ = io_service<SetValues>("set_values", [this](const auto &req, auto &res) {
      res = execute(req.kind, req.values);
    });
    get_srv_ = create_service<GetState>("get_state", [this](
        GetState::Request::SharedPtr, GetState::Response::SharedPtr res) {
      res->state = cached_snapshot();
      res->success = !res->state.stale;
      res->message = res->state.status;
    });
    enable_srv_ = io_service<SetEnabled>("set_enabled", [this](const auto &req, auto &res) {
      res.success = set_enabled(req.enabled, res.message);
    }, [](const auto &req) { return !req.enabled; });
    stop_srv_ = io_service<Trigger>("stop", [this](const auto &, auto &res) {
      res.success = set_stop(true, res.message);
    }, [](const auto &) { return true; });
    clear_stop_srv_ = io_service<Trigger>("clear_stop", [this](const auto &, auto &res) {
      res.success = set_stop(false, res.message);
    });
    clear_srv_ = io_service<Trigger>("clear_errors", [this](const auto &, auto &res) { res = clear_errors(); });
    reconnect_srv_ = io_service<Trigger>("reconnect", [this](const auto &, auto &res) { res = reconnect(); });
    publish_all_feedback();
    cache_state();
    state_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / state_rate), [this] { publish_state(); });
    RCLCPP_INFO(get_logger(), "%s hand on %s, ID %d; command input %s; serial_read_mode=%s",
                side.c_str(), serial.port.c_str(), serial.hand_id,
                startup_enable_ ? "opens after initial feedback" : "disabled", read_mode_.c_str());
    worker_ = std::thread([this] {
      try { io_loop(); }
      catch (const std::exception &e) {
        device_->disconnect();
        if (rclcpp::ok()) RCLCPP_ERROR(get_logger(), "Serial worker stopped: %s", e.what());
      }
    });
  }

  ~HandNode() override {
    stopping_ = true;
    wake_.notify_all();
    if (worker_.joinable()) worker_.join();
    // Shutdown never sends a target, replays queued work, or writes emergency stop.
  }

 private:
  struct Job {
    std::function<void(bool)> run;
    uint64_t epoch;
  };
  // Only this worker touches driver state and the serial device. ROS callbacks
  // enqueue bounded work or copy a snapshot; they never wait for serial I/O.
  template<typename Service, typename Operation>
  typename rclcpp::Service<Service>::SharedPtr io_service(
      const std::string &name, Operation operation,
      std::function<bool(const typename Service::Request &)> urgent = {}) {
    return create_service<Service>(name, [this, operation, urgent](
        std::shared_ptr<rclcpp::Service<Service>> service,
        std::shared_ptr<rmw_request_id_t> header,
        std::shared_ptr<typename Service::Request> request) {
      auto run = [this, service, header, request, operation](bool cancelled) {
        typename Service::Response response;
        if (cancelled) response.message = "Queue full or cancelled by stop/disable; not executed";
        else { operation(*request, response); cache_state(); }
        if (rclcpp::ok()) service->send_response(*header, response);
      };
      if (!enqueue(run, urgent && urgent(*request))) run(true);
    });
  }
  bool enqueue(std::function<void(bool)> run, bool urgent = false) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    auto &queue = urgent ? urgent_jobs_ : jobs_;
    if (stopping_ || queue.size() >= 32) return false;
    if (urgent) { ++command_epoch_; latest_angle_ = nullptr; }
    queue.push_back({std::move(run), command_epoch_});
    wake_.notify_one();
    return true;
  }
  template<typename Message> void queue_command(uint8_t kind, const Message &message) {
    auto run = [this, kind, message](bool cancelled) {
      if (!cancelled) topic_command(kind, message);  // Timestamp checked at execution, not receipt.
      else {
        Result response;
        response.header.stamp = now(); response.command_id = message.command_id;
        response.message = "Queue full or cancelled by stop/disable; not executed";
        result_pub_->publish(response);
      }
    };
    if (kind == 0) {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      latest_angle_ = std::move(run);  // Like QoS depth=1: superseded targets have no execution ACK.
      angle_epoch_ = command_epoch_;
      wake_.notify_one();
    } else if (!enqueue(run)) run(true);
  }
  void io_loop() {
    unsigned feedback_budget = 0;
    while (!stopping_ && rclcpp::ok()) {
      Job job;
      bool have_job = false, cancelled = false;
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (!urgent_jobs_.empty()) {
          job = std::move(urgent_jobs_.front()); urgent_jobs_.pop_front(); have_job = true;
        } else if (!jobs_.empty()) {
          job = std::move(jobs_.front()); jobs_.pop_front(); have_job = true;
          cancelled = job.epoch != command_epoch_;
        } else if (latest_angle_ && feedback_budget == 0 && !required_feedback_due()) {
          job = {std::move(latest_angle_), angle_epoch_}; latest_angle_ = nullptr; have_job = true;
          cancelled = job.epoch != command_epoch_;
        }
      }
      if (have_job) {
        try { job.run(cancelled); }
        catch (const std::exception &e) { fault(e.what()); }
        feedback_budget = feedback_words_per_command_;
      }
      if (stopping_ || !rclcpp::ok()) break;
      const bool polled = poll_one();
      if (!polled) feedback_budget = 0;
      else if (feedback_budget) --feedback_budget;
      if (!ready()) enabled_ = false;
      for (size_t i = 0; i < feedback_pubs_.size(); ++i)
        if (samples_[i].published_valid != fresh(i)) publish_feedback(i);
      if (touch_.valid && !fresh(6)) { touch_.valid = false; touch_pub_->publish(touch_); }
      cache_state();
      if (!polled && !have_job) {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        wake_.wait_for(lock, std::chrono::milliseconds(1), [this] {
          return stopping_ || !jobs_.empty() || !urgent_jobs_.empty() || latest_angle_;
        });
      }
    }
  }
  template<typename T> T parameter(const std::string &name, const T &value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }
  int integer_parameter(const std::string &name, int64_t value, int64_t lo, int64_t hi) {
    const auto result = parameter<int64_t>(name, value);
    if (result < lo || result > hi) throw std::invalid_argument(name + " outside allowed range");
    return static_cast<int>(result);
  }
  double rate(const std::string &name, double value, bool optional = false) {
    const auto result = parameter<double>(name, value);
    if (!std::isfinite(result) || result > 100 || (result < 0.1 && !(optional && result == 0)))
      throw std::invalid_argument(name + " must be in [0.1, 100] Hz" + (optional ? ", or 0 to disable" : ""));
    return result;
  }
  void configure_joint_states() {
    const bool publish = parameter<bool>("publish_joint_states", false);
    const bool confirmed = parameter<bool>("joint_mapping_confirmed", false);
    if (!publish) return;
    if (!confirmed) throw std::invalid_argument("joint_states require joint_mapping_confirmed=true");
    const auto zero = reference_zero();
    zeros_ = parameter<std::vector<double>>("joint_zero_raw", {zero.begin(), zero.end()});
    directions_ = parameter<std::vector<double>>("joint_direction", {-1,-1,-1,1,-1,1,-1,-1,-1,-1,-1,-1,-1});
    if (zeros_.size() != 13 || directions_.size() != 13)
      throw std::invalid_argument("joint_zero_raw and joint_direction must have 13 entries");
    for (size_t i = 0; i < 13; ++i)
      if (!std::isfinite(zeros_[i]) || (directions_[i] != 1 && directions_[i] != -1))
        throw std::invalid_argument("Joint zeros must be finite, directions must be +1 or -1");
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 5);
  }
  bool fresh(size_t i) const {
    return device_->connected() && samples_[i].acquired && rates_[i] > 0 &&
        std::chrono::duration<double>(Steady::now() - samples_[i].at).count() <= 3.0 / rates_[i] + 0.2;
  }
  bool ready() const { return fresh(0) && fresh(5); }
  bool required_feedback_due() const {
    // New commands must not consume the bandwidth needed to keep their own
    // angle/error prerequisites current. Disabled/faulted commands still get
    // an immediate rejection instead of waiting for unavailable feedback.
    return enabled_ && device_->connected() &&
        (Steady::now() >= samples_[0].due || Steady::now() >= samples_[5].due);
  }
  bool no_errors() const {
    return std::all_of(state_.error_code.begin(), state_.error_code.end(), [](int16_t x) { return x == 0; });
  }
  State snapshot() {
    state_.header.stamp = now();
    state_.connected = device_->connected();
    state_.enabled = enabled_;
    state_.angle_valid = fresh(0);
    state_.force_valid = fresh(1);
    state_.current_valid = fresh(2);
    state_.temperature_valid = fresh(3);
    state_.motor_status_valid = fresh(4);
    state_.error_valid = fresh(5);
    state_.stale = !state_.angle_valid || !state_.error_valid;
    if (!state_.connected) state_.status = fault_message_;
    else if (state_.stale) state_.status = "Waiting for fresh angle and error feedback";
    else if (!no_errors()) state_.status = "Device reports motor errors";
    else state_.status = enabled_ ? "Commands enabled" : "Commands disabled";
    return state_;
  }
  void cache_state() {
    const auto state = snapshot();
    std::lock_guard<std::mutex> lock(cache_mutex_);
    cached_state_ = state;
    cached_samples_ = samples_;
  }
  State cached_snapshot() {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    auto state = cached_state_;
    state.sequence = sequence_;
    state.header.stamp = now();
    state.connected = device_->connected();
    const std::array<bool *, 6> valid{&state.angle_valid, &state.force_valid, &state.current_valid,
        &state.temperature_valid, &state.motor_status_valid, &state.error_valid};
    for (size_t i = 0; i < valid.size(); ++i)
      *valid[i] = state.connected && cached_samples_[i].acquired && rates_[i] > 0 &&
          std::chrono::duration<double>(Steady::now() - cached_samples_[i].at).count() <= 3.0 / rates_[i] + 0.2;
    state.stale = !state.angle_valid || !state.error_valid;
    if (state.stale) {
      state.enabled = false;
      if (state.connected) state.status = "Waiting for fresh angle and error feedback";
    }
    return state;
  }
  void invalidate_feedback() {
    for (auto &sweep : sweeps_) sweep.values.clear();
    for (auto &sample : samples_) sample.acquired = false;
    touch_.valid = false;
    touch_pub_->publish(touch_);
    publish_all_feedback();
  }
  void fault(const std::string &message) {
    enabled_ = startup_enable_ = false;
    device_->disconnect();
    fault_message_ = "Communication fault; explicit reconnect required: " + message;
    RCLCPP_ERROR(get_logger(), "%s", fault_message_.c_str());
    invalidate_feedback();
  }
  bool set_enabled(bool desired, std::string &message) {
    startup_enable_ = false;
    if (!desired) {
      enabled_ = false;
      message = "Commands disabled; device targets unchanged";
      return true;
    }
    if (!device_->connected()) { message = "Device disconnected"; return false; }
    if (!ready()) { message = "Fresh angle and error feedback required"; return false; }
    if (!no_errors()) { message = "Device reports errors; clear them first"; return false; }
    if (!enabled_) enabled_after_ns_ = now().nanoseconds();
    enabled_ = true;
    message = "Commands enabled; emergency stop unchanged";
    return true;
  }
  // Only explicit stop/clear_stop services write the emergency-stop register.
  bool set_stop(bool stopped, std::string &message) {
    enabled_ = startup_enable_ = false;
    try {
      device_->write_register(1301, {static_cast<int16_t>(stopped)});
      message = stopped ? "Emergency stop acknowledged; commands disabled" :
                          "Emergency stop cleared; commands disabled";
      return true;
    } catch (const std::exception &e) { fault(e.what()); message = fault_message_; return false; }
  }
  Trigger::Response clear_errors() {
    Trigger::Response response;
    try {
      device_->write_register(1003, {1});
      sweeps_[5].values.clear();  // Do not finish a sweep containing pre-clear error codes.
      samples_[5].acquired = false;
      samples_[5].due = Steady::now();
      publish_feedback(5);
      response.success = true;
      response.message = "Clear-errors acknowledged; waiting for fresh error feedback";
    } catch (const std::exception &e) { fault(e.what()); response.message = fault_message_; }
    return response;
  }
  Trigger::Response reconnect() {
    Trigger::Response response;
    if (enabled_) { response.message = "Stop or disable before reconnecting"; return response; }
    startup_enable_ = false;
    device_->disconnect();
    invalidate_feedback();
    try {
      device_->connect();
      read_mode_resolved_ = false;  // Re-verify block replies on the new session.
      for (auto &sample : samples_) sample.due = Steady::now();
      response.success = true;
      response.message = "Reconnected; commands disabled";
    } catch (const std::exception &e) { fault(e.what()); response.message = fault_message_; }
    return response;
  }
  // Skip -1 registers outright: stored targets may be outside the manual limits.
  void write_command(const PreparedCommand &command, bool partial) {
    if (!partial) {
      device_->write_register(command.address, {command.values.begin(), command.values.end()});
      return;
    }
    size_t completed = 0;
    for (size_t i = 0; i < command.values.size(); ++i) {
      if (command.values[i] == -1) continue;
      try { device_->write_register(static_cast<uint16_t>(command.address + i), {command.values[i]}); }
      catch (const std::exception &e) {
        throw std::runtime_error("Angle write failed at channel " + std::to_string(i) + " after " +
            std::to_string(completed) + " completed writes; failed write may have executed; " +
            "remaining channels not sent: " + e.what());
      }
      ++completed;
    }
  }
  SetValues::Response execute(uint8_t kind, const JointValues &requested) {
    SetValues::Response response;
    if (!enabled_ || !device_->connected()) {
      response.message = "Commands disabled or device disconnected";
      return response;
    }
    if (!ready() || !no_errors()) {
      enabled_ = false;
      response.message = "Feedback stale or device error; commands disabled";
      return response;
    }
    try {
      const auto command = prepare_command(kind, requested);
      const bool partial = kind == 0 && std::find(requested.begin(), requested.end(), -1) != requested.end();
      write_command(command, partial);
      response.success = true;
      response.applied_values = command.values;
      response.clamped = command.clamped;
      const bool clamped = std::any_of(command.clamped.begin(), command.clamped.end(), [](bool v) { return v; });
      response.message = clamped ? "Targets clamped to configured limits; write acknowledged" : "Command completed";
      // Feedback has its own cadence. Forcing another full sweep after every
      // command would monopolize the bus and starve touch/error feedback.
    } catch (const std::invalid_argument &e) {
      response.message = e.what();
    } catch (const std::exception &e) {
      fault(e.what());
      response.message = fault_message_;
    }
    return response;
  }
  template<typename Message> void topic_command(uint8_t kind, const Message &command) {
    Result response;
    response.header.stamp = now();
    response.command_id = command.command_id;
    const auto &stamp = command.header.stamp;
    const int64_t stamp_ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    const double age = (now().nanoseconds() - stamp_ns) / 1e9;
    if (stamp_ns <= 0 || stamp.nanosec >= 1000000000 || age > command_max_age_ || age < -0.1)
      response.message = "Command timestamp missing, expired, or in the future";
    else if (enabled_ && stamp_ns < enabled_after_ns_)
      response.message = "Command timestamp predates the current enable";
    else {
      const auto result = execute(kind, command.values);
      response.accepted = result.success;
      response.message = result.message;
      response.applied_values = result.applied_values;
      response.clamped = result.clamped;
    }
    result_pub_->publish(response);
  }
  bool poll_one() {
    if (!device_->connected()) return false;
    if (!read_mode_resolved_) {
      resolve_read_mode();
      return true;
    }
    // A sweep is a sequential measurement, not simultaneous hardware sampling.
    // Never publish an incomplete/overlong sweep as a new valid sample.
    size_t i = samples_.size();
    auto earliest = Steady::time_point::max();
    for (size_t candidate = 0; candidate < samples_.size(); ++candidate) {
      if (rates_[candidate] == 0 || Steady::now() < samples_[candidate].due) continue;
      auto deadline = samples_[candidate].due + std::chrono::duration_cast<Steady::duration>(
          std::chrono::duration<double>(1.0 / rates_[candidate]));
      if ((candidate == 0 || candidate == 5) && (!samples_[candidate].acquired || enabled_))
        deadline = Steady::time_point::min();
      if (deadline < earliest) { earliest = deadline; i = candidate; }
    }
    if (i == samples_.size()) return false;
    auto &sweep = sweeps_[i];
    // Slow groups can pause for commands or urgent feedback. Their timestamp
    // remains the oldest read, and a one-second-old partial sweep is discarded.
    if (!sweep.values.empty() && Steady::now()-sweep.started > std::chrono::seconds(1))
      sweep.values.clear();
    if (sweep.values.empty()) {
      sweep.started = Steady::now();
      sweep.stamp = now();
    }
    static constexpr std::array<uint16_t, 7> addresses{1136,1150,1164,1206,1192,1178,3000};
    const size_t group_size = i == 6 ? 34u : 13u;
    try {
      // Block: the whole group per call (13 = 12+1, 34 = 32+2 words, see core).
      // Single: one register per call.
      const auto words = block_reads_ ? device_->read_register(addresses[i], group_size) :
          device_->read_register(addresses[i] + sweep.values.size(), 1);
      sweep.values.insert(sweep.values.end(), words.begin(), words.end());
      if (sweep.values.size() != group_size) return true;
      if (Steady::now() - sweep.started > std::chrono::seconds(1)) {
        sweep.values.clear();
        return true;
      }
      if (is_placeholder_feedback(sweep.values) || (i == 0 && is_placeholder_angle_feedback(sweep.values))) {
        if (block_reads_ && read_mode_ == "auto") {
          // Known block-read firmware defect: never publish it, fall back.
          apply_read_mode(false, "block reply filler at register " + std::to_string(addresses[i]));
          return true;
        }
        throw std::runtime_error("Invalid feedback at register " + std::to_string(addresses[i]));
      }
      if (i == 6) publish_touch(decode_touch_registers(sweep.values), sweep.stamp);
      else {
        std::copy(sweep.values.begin(), sweep.values.end(), feedback_values(i).begin());
        feedback_stamp(i) = sweep.stamp;  // Oldest register read, not completion time.
      }
      auto &sample = samples_[i];
      sample.at = sweep.started;
      sample.acquired = true;
      sample.due = sample.at + std::chrono::duration_cast<Steady::duration>(std::chrono::duration<double>(1.0 / rates_[i]));
      sweep.values.clear();
      if (i < feedback_pubs_.size()) publish_feedback(i);
      if (i == 0) publish_joint_sample();
      if (i == 5 && !no_errors()) enabled_ = false;
      if (startup_enable_ && ready()) {
        std::string message;
        if (!set_enabled(true, message)) RCLCPP_WARN(get_logger(), "Enable rejected: %s", message.c_str());
      }
    } catch (const BlockReadFiller &e) {
      // Known block-read firmware defect, detected per transaction: the
      // sample is never published. auto falls back; forced block faults.
      if (block_reads_ && read_mode_ == "auto") apply_read_mode(false, e.what());
      else fault(e.what());
    } catch (const std::exception &e) { fault(e.what()); }
    return true;  // Return to command scheduler after ONE group or register read.
  }
  // Runs once per serial session, on the I/O thread, before feedback polling.
  void resolve_read_mode() {
    read_mode_resolved_ = true;
    if (read_mode_ != "auto") {
      apply_read_mode(read_mode_ == "block", "");
      return;
    }
    try {
      std::string detail;
      const bool verified = verify_block_reads(detail);
      apply_read_mode(verified, detail);
    } catch (const BlockReadFiller &e) { apply_read_mode(false, e.what()); }
    catch (const std::exception &e) { fault(std::string("Read-mode verification: ") + e.what()); }
  }
  static std::string join(const std::vector<int16_t> &values) {
    std::string text;
    for (size_t i = 0; i < values.size(); ++i) text += (i ? "," : "") + std::to_string(values[i]);
    return text;
  }
  // Read-only: compares one block transaction with per-register reads of the
  // same span. Angle targets are static (no write precedes this), angles are
  // bracketed by two per-register sweeps so slow residual motion still passes.
  bool verify_block_reads(std::string &detail) {
    struct Span { uint16_t address; int tolerance; bool bracket; const char *name; };
    static constexpr std::array<Span, 3> spans{{
        {1080, 0, false, "angle targets"}, {1136, 20, true, "angles"}, {1206, 3, false, "temperatures"}}};
    bool informative = false;
    for (const auto &span : spans) {
      const auto before = span.bracket ? device_->read_register(span.address, 13, ReadMode::single) :
                                         std::vector<int16_t>{};
      const auto block = device_->read_register(span.address, 13, ReadMode::block);
      const auto single = device_->read_register(span.address, 13, ReadMode::single);
      for (size_t k = 0; k < 13; ++k) {
        const int lo = std::min<int>(single[k], span.bracket ? before[k] : single[k]) - span.tolerance;
        const int hi = std::max<int>(single[k], span.bracket ? before[k] : single[k]) + span.tolerance;
        if (block[k] < lo || block[k] > hi) {
          detail = std::string(span.name) + " at register " + std::to_string(span.address + k) +
              ": block=[" + join(block) + "] single=[" + join(single) + "]";
          return false;
        }
      }
      informative = informative || std::any_of(single.begin() + 1, single.end(), [](int16_t v) { return v != 0; });
    }
    if (is_placeholder_feedback(device_->read_register(3000, 34, ReadMode::block))) {
      detail = "touch block reply at register 3000 is 0xAAAA/zero filler";
      return false;
    }
    if (!informative) {
      detail = "registers too uniform to distinguish block filler from data";
      return false;
    }
    return true;
  }
  // Per-register polling cannot sustain block-mode rates (one transaction per
  // word); cap at the rates measured on the per-register hardware link.
  void apply_read_mode(bool block, const std::string &detail) {
    static constexpr std::array<double, 7> single_caps{5.0, 2.0, 2.0, 1.0, 1.0, 1.0, 1.0};
    block_reads_ = block;
    device_->set_single_register_reads(!block);
    for (auto &sweep : sweeps_) sweep.values.clear();
    rates_ = configured_rates_;
    feedback_words_per_command_ = configured_feedback_per_command_ ? configured_feedback_per_command_ :
        (block ? 1u : 4u);
    if (!block)
      for (size_t k = 0; k < rates_.size(); ++k) rates_[k] = std::min(rates_[k], single_caps[k]);
    if (block) {
      RCLCPP_INFO(get_logger(), "Serial feedback: chunked block reads (13 = 12+1, 34 = 32+2 words)%s",
                  read_mode_ == "auto" ? " (verified against per-register reads)" : "");
    } else if (read_mode_ == "auto") {
      RCLCPP_WARN(get_logger(), "Block register reads unusable on this link (%s); falling back to "
                  "per-register reads, feedback rates capped at 5/2/2/1/1 Hz", detail.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Serial feedback: per-register reads, rates capped at 5/2/2/1/1 Hz");
    }
  }
  void publish_touch(const TouchData &data, const builtin_interfaces::msg::Time &stamp) {
    touch_.header.stamp = stamp;
    touch_.valid = true;
    for (size_t i = 0; i < 5; ++i) {
      touch_.normal_force_n[i] = data.normal_raw[i] * 0.01;
      touch_.tangential_force_n[i] = data.tangential_raw[i] * 0.01;
      touch_.direction_deg[i] = data.direction_deg[i];
      touch_.direction_valid[i] = data.direction_deg[i] <= 359 && data.tangential_raw[i] != 0xffff;
      touch_.proximity[i] = data.proximity[i];
    }
    touch_.palm_raw = data.palm_raw;
    touch_pub_->publish(touch_);
  }
  void publish_joint_sample() {
    if (!joint_pub_) return;
    sensor_msgs::msg::JointState message;
    message.header = state_.header;
    message.header.stamp = state_.angle_stamp;
    message.name.assign(state_.joint_names.begin(), state_.joint_names.end());
    for (size_t i = 0; i < 13; ++i)
      message.position.push_back((state_.angle_raw[i] - zeros_[i]) * directions_[i] * 3.14159265358979323846 / 1800.0);
    joint_pub_->publish(message);
  }
  JointValues &feedback_values(size_t i) {
    const std::array<JointValues *, 6> fields{&state_.angle_raw, &state_.force_raw, &state_.current_ma,
        &state_.temperature_c, &state_.motor_status, &state_.error_code};
    return *fields[i];
  }
  builtin_interfaces::msg::Time &feedback_stamp(size_t i) {
    const std::array<builtin_interfaces::msg::Time *, 6> fields{
        &state_.angle_stamp, &state_.force_stamp, &state_.current_stamp,
        &state_.temperature_stamp, &state_.motor_status_stamp, &state_.error_stamp};
    return *fields[i];
  }
  void publish_feedback(size_t i) {
    static constexpr std::array<const char *, 6> units{"0.1 deg", "g", "mA", "degC", "code", "code"};
    Feedback message;
    message.header.frame_id = state_.header.frame_id;
    message.header.stamp = feedback_stamp(i);
    message.valid = fresh(i);
    message.unit = units[i];
    message.joint_names = state_.joint_names;
    message.values = feedback_values(i);
    message.channel_present.fill(true);
    if (i == 1) message.channel_present = state_.force_sensor_present;
    feedback_pubs_[i]->publish(message);
    samples_[i].published_valid = message.valid;
  }
  void publish_all_feedback() {
    for (size_t i = 0; i < feedback_pubs_.size(); ++i) publish_feedback(i);
  }
  void publish_state() {
    auto state = cached_snapshot();
    state.sequence = ++sequence_;
    state_pub_->publish(state);
  }

  struct Sample {
    Steady::time_point at{}, due{};
    bool acquired{false}, published_valid{false};
  };
  std::unique_ptr<SerialDevice> device_;
  bool enabled_{false}, startup_enable_{false};
  double command_max_age_{0.5};
  int64_t enabled_after_ns_{0};
  std::string fault_message_;
  std::vector<double> zeros_, directions_;
  State state_;
  Touch touch_;
  std::array<double, 7> rates_{}, configured_rates_{};
  std::string read_mode_{"auto"};
  bool block_reads_{false}, read_mode_resolved_{false};
  std::array<Sample, 7> samples_{};
  // queue_mutex_ is never held across I/O; cache_mutex_ only protects copies.
  std::mutex queue_mutex_, cache_mutex_;
  std::condition_variable wake_;
  std::deque<Job> jobs_, urgent_jobs_;
  std::function<void(bool)> latest_angle_;
  uint64_t command_epoch_{0}, angle_epoch_{0};
  std::atomic<bool> stopping_{false};
  std::thread worker_;
  unsigned feedback_words_per_command_{4}, configured_feedback_per_command_{0};
  State cached_state_;
  std::array<Sample, 7> cached_samples_{};
  uint64_t sequence_{0};
  struct Sweep {
    Steady::time_point started{};
    builtin_interfaces::msg::Time stamp{};
    std::vector<int16_t> values;
  };
  std::array<Sweep, 7> sweeps_{};
  rclcpp::Publisher<State>::SharedPtr state_pub_;
  std::array<rclcpp::Publisher<Feedback>::SharedPtr, 6> feedback_pubs_;
  rclcpp::Publisher<Touch>::SharedPtr touch_pub_;
  rclcpp::Publisher<Result>::SharedPtr result_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Subscription<Command>::SharedPtr command_sub_;
  std::array<rclcpp::Subscription<JointCommand>::SharedPtr, 5> joint_command_subs_;
  rclcpp::Service<SetValues>::SharedPtr set_srv_;
  rclcpp::Service<GetState>::SharedPtr get_srv_;
  rclcpp::Service<SetEnabled>::SharedPtr enable_srv_;
  rclcpp::Service<Trigger>::SharedPtr stop_srv_, clear_stop_srv_, clear_srv_, reconnect_srv_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};
}  // namespace rh5dg2

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try { rclcpp::spin(std::make_shared<rh5dg2::HandNode>()); }
  catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("rh5dg2_driver"), "%s", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
