/**
 * @file node.cpp
 * @brief 协调传感器输入、估计处理、会话切换和 ROS 发布。
 */
#include "node.hpp"
#include <sstream>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

namespace zlio::ros {
namespace {
/// 保存同一后验时刻的新旧里程计坐标系变换及其源代次。
void setResetBoundary(zlio::srv::ResetFrontend::Response& response,
                      std::uint64_t source_epoch, const State& previous, const State& current) {
    if (previous.time != current.time)
        throw std::logic_error("warm reset estimates must share the same timestamp");
    const auto stamp = makeTimeMessage(previous.time);
    const Eigen::Quaterniond rotation =
        (previous.pose.rotation * current.pose.rotation.conjugate()).normalized();
    const Vec3 translation = previous.pose.position - rotation * current.pose.position;
    response.has_boundary = true;
    response.source_epoch = source_epoch;
    response.boundary_stamp = stamp;
    response.old_from_new.translation.x = translation.x();
    response.old_from_new.translation.y = translation.y();
    response.old_from_new.translation.z = translation.z();
    response.old_from_new.rotation.x = rotation.x();
    response.old_from_new.rotation.y = rotation.y();
    response.old_from_new.rotation.z = rotation.z();
    response.old_from_new.rotation.w = rotation.w();
}
}  // namespace

/// 创建里程计对象和 ROS 传输接口。
OdometryNode::OdometryNode() : Node("zlio") {
    loadParameters();
    auto prepared = prepareInput();
    odometry_ = std::move(prepared.odometry);
    predictor_ = std::move(prepared.predictor);
    queue_ = std::move(prepared.queue);
    cloud_format_.maximum_points = input_limits_.maximum_lidar_points;
    decoder_ = std::make_unique<PointCloudDecoder>(cloud_format_);
    setupPublishers();
    setupServices();
    recovery_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { recoverInput(); });
    publishSession();
    if (!armed_)
        RCLCPP_INFO(get_logger(), "waiting for %s with data=true",
                    start_service_->get_service_name());
    startInput();
}

/// 停止输入并等待估计线程退出。
OdometryNode::~OdometryNode() {
    requestStop();
    if (worker_.joinable())
        worker_.join();
    stopSmoother();
}

/// 构造使用相同算法配置、历史容量和输出分辨率的替代会话资源。
OdometryNode::PreparedInput OdometryNode::prepareInput() const {
    PreparedInput prepared;
    prepared.odometry = std::make_unique<Odometry>(config_, input_limits_);
    prepared.odometry->setOutputResolution(config_.duet.smooth() && !config_.duet.adaptive() ? 0. : output_resolution_);
    prepared.predictor = std::make_unique<OutputPredictor>(
        Vec3(0, 0, -config_.gravity), config_.noise, input_limits_.imu_history);
    prepared.queue =
        std::make_unique<InputQueue>(maximum_queue_events_, input_limits_.maximum_lidar_points);
    return prepared;
}

/// 读取算法文件与 ROS 传输参数。
void OdometryNode::loadParameters() {
    const auto path = declare_parameter<std::string>("config_file", "");
    if (path.empty())
        throw std::invalid_argument("config_file is required");
    const auto profile = declare_parameter<std::string>("dual_profile", "legacy");
    const auto output_profile = declare_parameter<std::string>("output_profile", "debug");
    if (output_profile != "navigation" && output_profile != "debug" && output_profile != "calibration")
        throw std::invalid_argument("output_profile must be navigation, debug or calibration");
    publish_posterior_ = output_profile != "navigation";
    RCLCPP_INFO(get_logger(), "output_profile=%s", output_profile.c_str());
    frames_.body = declare_parameter<std::string>("body_frame", profile == "adaptive" ? "base_link" : "imu");
    if (profile == "adaptive" && frames_.body != "base_link")
        throw std::invalid_argument("Adaptive requires body_frame=base_link");
    const bool output_base = frames_.body == "base_link" &&
                             (profile == "adaptive" || profile == "race");
    std::optional<Pose> base_from_primary;
    config_ = loadConfig(path, base_from_primary);
    sources_[1].sensor = 1;
    if (base_from_primary) {
        const auto& bp = *base_from_primary;
        const auto& ps = config_.duet.primary_from_secondary;
        sources_[0].configure(bp, config_.self_radius, config_.self_box);
        sources_[1].configure({bp.rotation * ps.rotation, bp.apply(ps.position)},
                              config_.self_radius, config_.self_box);
        if (config_.self_box)
            RCLCPP_INFO(get_logger(), "base_link local self_box enabled");
        RCLCPP_INFO(get_logger(), "base_link XY self filter: radius %.3f m, all heights", config_.self_radius);
    } else if (output_base) {
        throw std::invalid_argument("base_link output requires base_from_primary");
    } else {
        RCLCPP_WARN(get_logger(), "No base_from_primary: base_link XY self filter disabled");
    }
    if (profile == "race") config_.duet.profile = DualProfile::Race;
    else if (profile == "adaptive") config_.duet.profile = DualProfile::Adaptive;
    else if (profile == "mapping") config_.duet.profile = DualProfile::Mapping;
    else if (profile != "legacy") throw std::invalid_argument("unknown dual_profile: " + profile);
    RCLCPP_INFO(get_logger(), "dual_profile=%s, state=%d, local_smoother=%d", profile.c_str(),
                config_.duet.joint() ? 21 : 15, static_cast<int>(config_.duet.smooth()));
    frames_.world = declare_parameter<std::string>("world_frame", "odom");
    if (output_base) {
        if (frames_.world == frames_.body)
            throw std::invalid_argument("world_frame must differ from base_link");
        base_output_.emplace().configure(config_.body_from_lidar, *base_from_primary);
        RCLCPP_INFO(get_logger(), "Navigation output: %s -> base_link (fixed mount)", frames_.world.c_str());
    }
    lidar_topic_ = declare_parameter<std::string>("lidar_topic", "/livox/lidar");
    secondary_topic_ = declare_parameter<std::string>("secondary_lidar_topic", "/livox/lidar2");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/livox/imu");
    input_type_ = declare_parameter<std::string>("input_type", "pointcloud2");
    cloud_format_.time_field = declare_parameter<std::string>("point_time_field", "offset_time");
    cloud_format_.time_scale = declare_parameter<double>("point_time_scale", 1e-9);
    cloud_format_.absolute_time = declare_parameter<bool>("point_time_absolute", false);
    livox_timebase_ = declare_parameter<bool>("livox_use_timebase", true);
    input_limits_.imu_history.maximum_duration =
        declare_parameter<double>("imu_history_seconds", 30);
    input_limits_.imu_history.maximum_interval =
        declare_parameter<double>("maximum_imu_interval", .1);
    const auto count = [this](const char* name, std::size_t initial) {
        const auto value =
            declare_parameter<std::int64_t>(name, static_cast<std::int64_t>(initial));
        if (value <= 0)
            throw std::invalid_argument(std::string(name) + " must be positive");
        return static_cast<std::size_t>(value);
    };
    input_limits_.imu_history.maximum_samples = count("maximum_imu_samples", 65536);
    input_limits_.maximum_lidar_points = count("maximum_buffered_points", 1000000);
    maximum_queue_events_ = count("maximum_queue_events", maximum_queue_events_);
    if (config_.duet.adaptive()) {
        secondary_timeout_ = declare_parameter<double>("secondary_timeout", secondary_timeout_);
        secondary_recovery_packets_ = count("secondary_recovery_packets", secondary_recovery_packets_);
        adaptive_input_.emplace(input_limits_.maximum_lidar_points, secondary_timeout_,
                                secondary_recovery_packets_);
    }
    output_resolution_ = declare_parameter<double>("output_resolution", .10);
    if ((config_.duet.race() || config_.duet.adaptive()) && !(output_resolution_ > 0.))
        throw std::invalid_argument("race requires a positive output_resolution");
    imu_acceleration_scale_ = declare_parameter<double>("imu_acceleration_scale", 1.);
    if (!std::isfinite(imu_acceleration_scale_) || imu_acceleration_scale_ <= 0)
        throw std::invalid_argument("imu_acceleration_scale must be finite and positive");
    armed_ = !declare_parameter<bool>("wait_for_start", false);
    reset_mode_ = declare_parameter<std::string>("reset_mode", "warm");
    coordinated_reset_ = declare_parameter<bool>("coordinated_reset", false);
    if (reset_mode_ != "warm" && reset_mode_ != "cold")
        throw std::invalid_argument("reset_mode must be warm or cold");
}

/// 创建里程计和坐标变换发布器。
void OdometryNode::setupPublishers() {
    extrinsic_pub_=create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/tdt_duet/primary_from_secondary",rclcpp::QoS(10));
    duet_status_pub_=create_publisher<std_msgs::msg::String>("/tdt_duet/status",rclcpp::QoS(10));
    if (config_.duet.smooth())
        smoother_status_ = create_publisher<std_msgs::msg::String>("/tdt_duet/smoother_status",10);
    if (base_output_) {
        accel_pub_ = create_publisher<geometry_msgs::msg::AccelStamped>("zlio/base_accel", 20);
        if (publish_posterior_)
            body_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("frontend/cloud_body", 5);
        odom_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("frontend/cloud_odom", 5);
    }
    if (config_.duet.adaptive()) {
        recent_pub_ = create_publisher<zlio::msg::FrontendFrame>(
            "frontend/recent_frame", rclcpp::SensorDataQoS().keep_last(8));
        freeze_sub_ = create_subscription<std_msgs::msg::String>("frontend/freeze", 1,
            [this](std_msgs::msg::String::ConstSharedPtr msg) {
                if (msg->data == std::to_string(reset_cache_.frontendInstanceId()) + ":" +
                                 std::to_string(epoch_)) freeze_requested_ = true;
            });
    }
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry", rclcpp::QoS(200));
    if (publish_posterior_)
        posterior_pub_ = create_publisher<nav_msgs::msg::Odometry>("lidar_odometry", rclcpp::QoS(100));
    frame_pub_ = create_publisher<zlio::msg::FrontendFrame>("frontend/frame",
                                                                               rclcpp::QoS(64));
    prediction_pub_ = create_publisher<zlio::msg::FrontendOdometry>(
        "frontend/odometry", rclcpp::QoS(200));
    session_pub_ = create_publisher<zlio::msg::FrontendSession>(
        "frontend/session", rclcpp::QoS(1).transient_local());
    if (declare_parameter<bool>("publish_tf", true) ||
        (config_.duet.profile == DualProfile::Legacy && config_.duet.smooth()))
        broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    if (base_output_ && broadcaster_) {
        // The dynamic child is the pivot. Keep the physical sensors below it.
        const Pose& ib = base_output_->imu_from_base;
        const auto q = ib.rotation.conjugate();
        const Vec3 p = -(q * ib.position);
        geometry_msgs::msg::TransformStamped tf;
        tf.header.frame_id = frames_.body;
        tf.header.stamp = now();
        tf.child_frame_id = "imu";
        tf.transform.translation.x = p.x();
        tf.transform.translation.y = p.y();
        tf.transform.translation.z = p.z();
        tf.transform.rotation.x = q.x();
        tf.transform.rotation.y = q.y();
        tf.transform.rotation.z = q.z();
        tf.transform.rotation.w = q.w();
        mount_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
        mount_->sendTransform(tf);
    }
}

/// 创建输入启用、停止和幂等重置服务。
void OdometryNode::setupServices() {
    start_service_ = create_service<std_srvs::srv::SetBool>(
        "/localization_start", [this](std_srvs::srv::SetBool::Request::ConstSharedPtr request,
                                      std_srvs::srv::SetBool::Response::SharedPtr response) {
            if (!request->data) {
                response->success = false;
                response->message = "start request requires data=true";
                return;
            }
            if (queue_->failed() ||
                finished_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
                response->success = false;
                response->message = "odometry is stopped; reset is required before starting";
                return;
            }
            response->success = true;
            response->message = armed_ ? "sensor input is already enabled" : "sensor input enabled";
            if (!armed_)
                RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
            armed_ = true;
        });
    reset_service_ = create_service<zlio::srv::ResetFrontend>(
        "/zlio/reset_internal",
        [this](zlio::srv::ResetFrontend::Request::SharedPtr request,
               zlio::srv::ResetFrontend::Response::SharedPtr response) {
            reset(*request, *response);
        });
    stop_service_ = create_service<std_srvs::srv::Trigger>(
        "stop", [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
                       std_srvs::srv::Trigger::Response::SharedPtr response) {
            requestStop();
            finished_future_.wait();
            response->success = !queue_->failed();
            response->message =
                queue_->failed() ? "odometry stopped after an error" : "odometry stopped";
        });
}

/// 按配置建立传感器订阅。
void OdometryNode::setupSubscriptions() {
    // 传感器与 reset 共用默认互斥回调组；估计线程独立运行。
    const auto epoch = epoch_;
    if (config_.duet.enabled && get_node_topics_interface()->resolve_topic_name(secondary_topic_) == get_node_topics_interface()->resolve_topic_name(lidar_topic_))
        throw std::invalid_argument("dual input requires two distinct LiDAR topics");
    if (config_.duet.enabled && input_type_ == "livox") {
        secondary_livox_sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
            secondary_topic_, rclcpp::SensorDataQoS().keep_last(200),
            [this, epoch](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message) {
                if (armed_ && epoch == epoch_)
                    onLivox(message, 1);
            });
    } else if (config_.duet.enabled && input_type_ == "pointcloud2") {
        secondary_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(secondary_topic_,
            rclcpp::SensorDataQoS().keep_last(200),[this,epoch](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
                if(armed_ && epoch==epoch_) onCloud(message,1);
            });
    }
    rclcpp::SubscriptionOptions imu_options, cloud_options;
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS().keep_last(4000),
        [this, epoch](sensor_msgs::msg::Imu::ConstSharedPtr message) {
            if (armed_ && epoch == epoch_)
                onImu(message);
        },
        imu_options);
    if (input_type_ == "pointcloud2") {
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            lidar_topic_, rclcpp::SensorDataQoS().keep_last(200),
            [this, epoch](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
                if (armed_ && epoch == epoch_)
                    onCloud(message);
            },
            cloud_options);
    } else if (input_type_ == "livox") {
        livox_sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
            lidar_topic_, rclcpp::SensorDataQoS().keep_last(200),
            [this, epoch](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message) {
                if (armed_ && epoch == epoch_)
                    onLivox(message);
            },
            cloud_options);
    } else
        throw std::invalid_argument("input_type must be pointcloud2 or livox");
}

/// 在新会话中建立输入准入与工作线程，并保证启动失败后仍可完成停止。
void OdometryNode::startInput() {
    base_acceleration_ = BaseAcceleration{};
    recent_ = RecentFrame{};
    recent_sequence_ = 0;
    frozen_ = false;
    freeze_requested_ = false;
    finished_ = std::promise<void>();
    finished_future_ = finished_.get_future().share();
    pending_input_restart_ = false;
    allow_input_restart_ = true;
    reset_required_ = false;
    input_failed_ = false;
    failure_reported_ = false;
    try {
        setupSubscriptions();
        startSmoother();
        worker_ = std::thread([this] { work(); });
    } catch (...) {
        stopSmoother();
        finished_.set_value();
        throw;
    }
}

/// 串行关闭传感器订阅，按指定模式结束队列并汇合估计线程。
void OdometryNode::closeInput(InputQueue::CloseMode mode) {
    imu_sub_.reset();
    cloud_sub_.reset();
    secondary_sub_.reset();
    secondary_livox_sub_.reset();
    livox_sub_.reset();
    queue_->close(mode);
    if (worker_.joinable())
        worker_.join();
    stopSmoother();
}

/// 接收 IMU 并发布当前预测状态。
void OdometryNode::onImu(sensor_msgs::msg::Imu::ConstSharedPtr message) {
    const InputQueue::Admission input(*queue_);
    if (!input)
        return;
    try {
        Imu sample{messageTime(message->header.stamp),
                   Vec3(message->angular_velocity.x, message->angular_velocity.y,
                        message->angular_velocity.z),
                   imu_acceleration_scale_ * Vec3(message->linear_acceleration.x,
                                                  message->linear_acceleration.y,
                                                  message->linear_acceleration.z)};
        std::optional<Estimate> output;
        Vec3 gravity;
        {
            std::lock_guard<std::mutex> lock(prediction_mutex_);
            output = predictor_->addImu(sample);
            gravity = predictor_->gravity();
        }
        if (output) {
            publish(*output, sample.angular_velocity);
            if (base_output_) {
                const auto accel = base_acceleration_.push(
                    output->state, sample, gravity, base_output_->imu_from_base);
                if (accel) accel_pub_->publish(*accel);
            }
        }
        queue_->push(sample);
    } catch (const InputDiscontinuity& error) {
        interruptInput(std::string("IMU input interrupted: ") + error.what());
    } catch (const std::exception& error) {
        fail(std::string("IMU input failed: ") + error.what());
    }
}

/// 解码点云并加入输入通道。
void OdometryNode::onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr message, std::uint8_t sensor) {
    const InputQueue::Admission input(*queue_);
    if (!input)
        return;
    try {
        auto points = decoder_->decode(*message, sources_.at(sensor));
        if (sensor && config_.duet.adaptive() && points.empty()) return;
        queue_->push(std::move(points));
    } catch (const std::exception& error) {
        if (sensor && config_.duet.adaptive()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "discarding secondary PointCloud2 packet: %s", error.what());
            return;
        }
        fail(std::string("PointCloud2 input failed: ") + error.what());
    }
}

/// 解码有效 Livox 回波并加入输入通道。
void OdometryNode::onLivox(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message,
                           std::uint8_t sensor) {
    const InputQueue::Admission input(*queue_);
    if (!input)
        return;
    try {
        if (message->point_num != message->points.size())
            throw std::invalid_argument("Livox point_num does not match the points array size");
        if (message->points.size() > input_limits_.maximum_lidar_points ||
            message->points.size() > (std::size_t{1} << 31))
            throw std::length_error("Livox packet point limit exceeded");
        const Time begin = livox_timebase_ ? static_cast<Time>(message->timebase)
                                           : messageTime(message->header.stamp);
        Scan scan;
        scan.reserve(message->points.size());
        const auto& source = sources_.at(sensor);
        for (std::size_t i = 0; i < message->points.size(); ++i) {
            const auto& point = message->points[i];
            if ((point.tag & 0x30) != 0 && (point.tag & 0x30) != 0x10)
                continue;
            scan.push_back(source.decode({point.x, point.y, point.z}, begin + point.offset_time));
            scan.back().source_index = static_cast<std::uint32_t>(i);
        }
        if (sensor && config_.duet.adaptive() && scan.empty()) return;
        queue_->push(std::move(scan));
    } catch (const std::exception& error) {
        if (sensor && config_.duet.adaptive()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "discarding secondary Livox packet: %s", error.what());
            return;
        }
        fail(std::string("Livox input failed: ") + error.what());
    }
}

/// 关闭新的输入准入并排空已接收事件。
void OdometryNode::requestStop() {
    allow_input_restart_ = false;
    pending_input_restart_ = false;
    queue_->close();
}

/// 锁存普通输入失败，取消待处理事件并禁止自动重试。
void OdometryNode::markInputFailed() {
    allow_input_restart_ = false;
    pending_input_restart_ = false;
    queue_->close(InputQueue::CloseMode::Cancel);
    input_failed_ = true;
}

/// 取消待处理输入并报告运行错误。
void OdometryNode::fail(const std::string& reason) {
    markInputFailed();
    RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
}

/// 取消旧输入并合并重复中断，由串行恢复回调等待所有准入退出。
void OdometryNode::interruptInput(const std::string& reason) {
    queue_->close(InputQueue::CloseMode::Cancel);
    if (allow_input_restart_ && !pending_input_restart_.exchange(true))
        RCLCPP_WARN(get_logger(), "%s", reason.c_str());
}

/// 发布输入故障；可恢复中断在启动前重收数据，启动后切换或协调代次。
void OdometryNode::recoverInput() {
    if (input_failed_) {
        if (!failure_reported_) {
            reset_required_ = false;
            publishSession();
            failure_reported_ = true;
        }
        return;
    }
    if (!pending_input_restart_ || !allow_input_restart_)
        return;
    try {
        closeInput(InputQueue::CloseMode::Cancel);
        pending_input_restart_ = false;
        if (!allow_input_restart_)
            return;
        if (!has_posterior_) {
            auto prepared = prepareInput();
            odometry_ = std::move(prepared.odometry);
            predictor_ = std::move(prepared.predictor);
            queue_ = std::move(prepared.queue);
            sequence_ = 0;
            startInput();
            publishSession();
        } else if (coordinated_reset_) {
            reset_required_ = true;
            publishSession();
        } else {
            if (epoch_ == std::numeric_limits<std::uint64_t>::max())
                throw std::overflow_error("front-end epoch exhausted during input recovery");
            zlio::srv::ResetFrontend::Request request;
            request.requester_instance_id = reset_cache_.frontendInstanceId();
            request.target_epoch = epoch_ + 1;
            request.transaction_id = request.target_epoch;
            zlio::srv::ResetFrontend::Response response;
            reset(request, response);
            if (response.outcome != response.COMPLETED)
                fail("automatic input recovery failed: " + response.message);
        }
    } catch (const std::exception& error) {
        fail(std::string("input recovery failed: ") + error.what());
    }
}

/// 将最新后验提交给实时输出预测器。
void OdometryNode::commit(const Estimate& estimate) {
    std::lock_guard<std::mutex> lock(prediction_mutex_);
    // First accepted posterior, before the prediction callback or smoother can see it.
    if (base_output_ && !has_posterior_)
        base_output_->initialize(estimate.state.pose);
    if (!predictor_->correct(estimate, odometry_->gravity()))
        throw std::runtime_error("posterior commit time did not advance");
}

nav_msgs::msg::Odometry OdometryNode::outputOdometry(const Estimate& estimate,
                                                     const Vec3& omega) const {
    auto out = makeOdometryMessage(estimate, omega, frames_, config_.noise.gyro_sample_variance);
    if (base_output_)
        base_output_->convert(out, estimate.state.pose);
    return out;
}

sensor_msgs::msg::PointCloud2 OdometryNode::outputCloud(const std::vector<Vec3>& points,
                                                        const std_msgs::msg::Header& header) const {
    return makePointCloudMessage(points, header, frames_.body,
                                 base_output_ ? &base_output_->imu_from_base : nullptr);
}

void OdometryNode::publishCurrentCloud(const FrameResult& step, zlio::msg::FrontendFrame& message) {
    if (!base_output_ || step.cloud.empty()) return;
    const auto& header = message.odometry.header;
    if (body_cloud_ && body_cloud_->get_subscription_count()) {
        // Reuse this encoding for the atomic shadow packet when both are requested.
        message.cloud = outputCloud(step.cloud, header);
        body_cloud_->publish(message.cloud);
    }
    if (!step.rays.empty() && odom_cloud_->get_subscription_count()) {
        const auto& ow = base_output_->odom_from_world;
        const auto& wi = step.estimate.state.pose;
        const Pose oi{ow.rotation * wi.rotation, ow.apply(wi.position)};
        auto cloud = makeRayCloudMessage(step.cloud, step.rays, header, frames_.world, oi);
        if (cloud)
            odom_cloud_->publish(std::move(*cloud));
        else
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "skipping invalid odom ray cloud, geometry or source time mismatch");
    }
}

void OdometryNode::publishRecent(bool flush) {
    auto frame = recent_.take(flush);
    if (!frame) return;
    zlio::msg::FrontendFrame message;
    message.instance_id = reset_cache_.frontendInstanceId();
    message.epoch = epoch_;
    message.sequence = ++sequence_;
    message.begin = makeTimeMessage(frame->begin);
    message.odometry = outputOdometry(frame->estimate, frame->angular_velocity);
    message.matches = static_cast<std::uint32_t>(frame->matches);
    message.lidar_updated = frame->lidar_updated;
    message.cloud = outputCloud(frame->cloud, message.odometry.header);
    frame_pub_->publish(message);
}

/// 处理可用观测并发布后验结果。
void OdometryNode::collect(bool flush) {
    if (odometry_->initialized() && !has_posterior_) {
        commit(odometry_->estimate());
        has_posterior_ = true;
    }
    if (freeze_requested_ && !frozen_ && config_.duet.adaptive()) {
        // Linearize the last mapping publication with the first RecentFrame;
        // don't join a slow outstanding solver on the real-time processing path.
        {
            std::lock_guard<std::mutex> lock(smoother_mutex_);
            smoother_stopping_ = true;
            smoother_queue_.clear();
            frozen_ = true;
        }
        smoother_ready_.notify_one();
        odometry_->freezeMapping();
        RCLCPP_INFO(get_logger(), "adaptive: RACE, raw odometry and sequence preserved");
    }
    odometry_->setOutputRays(odom_cloud_ && odom_cloud_->get_subscription_count() > 0);
    auto results = odometry_->processAvailable(flush);
    if (!odometry_->initialized())
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000, "initialization: %s", odometry_->initializationStatus().reason.c_str());
    if (!results.empty())
        commit(results.back().estimate);
    if (adaptive_input_ && odometry_->initialized())
        adaptive_input_->checkRecovery(odometry_->estimate().state.time,
            [this](const Scan& probe) { return odometry_->secondaryConsistent(probe); });
    for (auto& result : results) {
        zlio::msg::FrontendFrame message;
        message.instance_id = reset_cache_.frontendInstanceId();
        message.epoch = epoch_;
        if (!config_.duet.smooth() && !config_.duet.race()) message.sequence = ++sequence_;
        message.begin = static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(result.begin));
        message.odometry = outputOdometry(result.estimate, result.angular_velocity);
        publishCurrentCloud(result, message);
        message.matches = static_cast<std::uint32_t>(result.matches);
        message.lidar_updated = result.lidar_updated;
        if (result.lag_packet || config_.duet.race() || frozen_) {
            std_msgs::msg::String status;
            std::ostringstream json;
            json << "{\"state_dimension\":15,\"points\":[" << result.duet_points[0] << "," << result.duet_points[1]
                 << "],\"matches_total\":" << result.matches << ",\"front_ms\":" << result.processing_ms;
            if (adaptive_input_)
                json << ",\"secondary_mode\":\"" << adaptive_input_->status()
                     << "\",\"secondary_checks\":" << adaptive_input_->consecutive();
            json << "}";
            status.data=json.str(); duet_status_pub_->publish(status);
            if (config_.duet.race() || frozen_) {
                if (posterior_pub_ && posterior_pub_->get_subscription_count())
                    posterior_pub_->publish(message.odometry);
                recent_.push(result);
                publishRecent(false);
                continue;
            }
            // A shadow subscriber cannot back-pressure the lag worker or advance its sequence.
            if (recent_pub_ && recent_pub_->get_subscription_count() &&
                message.lidar_updated && !result.cloud.empty()) {
                message.sequence = ++recent_sequence_;
                if (message.cloud.data.empty())
                    message.cloud = outputCloud(result.cloud, message.odometry.header);
                recent_pub_->publish(message);
            }
            if (!config_.duet.adaptive()) message.odometry.header.frame_id = "duet_raw_odom";
            if (posterior_pub_ && posterior_pub_->get_subscription_count())
                posterior_pub_->publish(message.odometry);
            {
                std::lock_guard<std::mutex> lock(smoother_mutex_);
                if (smoother_queue_.size()>=256) throw InputDiscontinuity("fixed-lag input backlog exceeded 256 windows");
                smoother_queue_.push_back(std::move(*result.lag_packet));
            }
            smoother_ready_.notify_one();
            continue;
        }
        message.cloud = outputCloud(result.cloud, message.odometry.header);
        if(config_.duet.enabled) {
            geometry_msgs::msg::PoseWithCovarianceStamped ext;
            ext.header=message.odometry.header;ext.header.frame_id="front_mid360";
            const auto& t=result.secondary_extrinsic.position; const auto& q=result.secondary_extrinsic.rotation;
            ext.pose.pose.position.x=t.x();ext.pose.pose.position.y=t.y();ext.pose.pose.position.z=t.z();
            ext.pose.pose.orientation.x=q.x();ext.pose.pose.orientation.y=q.y();
            ext.pose.pose.orientation.z=q.z();ext.pose.pose.orientation.w=q.w();
            // Internal [right rotation in L2, translation in L1] -> ROS [translation, left rotation in L1].
            Mat6 coordinates=Mat6::Zero();coordinates.topRightCorner<3,3>().setIdentity();
            coordinates.bottomLeftCorner<3,3>()=q.toRotationMatrix();
            const Mat6 published_covariance=coordinates*result.extrinsic_covariance*coordinates.transpose();
            for(int i=0;i<6;++i) for(int j=0;j<6;++j)
                ext.pose.covariance[6*i+j]=published_covariance(i,j);
            extrinsic_pub_->publish(ext);
            std::ostringstream json;
            json<<"{\"state_dimension\":21,\"points\":["<<result.duet_points[0]<<","<<result.duet_points[1]
                <<"],\"matches\":["<<result.duet_matches[0]<<","<<result.duet_matches[1]
                <<"],\"history\":["<<result.duet_history[0]<<","<<result.duet_history[1]
                <<"],\"front_ms\":"<<result.processing_ms<<",\"updated\":"<<(result.lidar_updated?"true":"false")<<"}";
            std_msgs::msg::String status;status.data=json.str();duet_status_pub_->publish(status);
        }
        if (posterior_pub_ && posterior_pub_->get_subscription_count())
            posterior_pub_->publish(message.odometry);
        frame_pub_->publish(message);
    }
    if (flush && (config_.duet.race() || frozen_)) publishRecent(true);
    if (const auto watermark = odometry_->posteriorWatermark()) {
        std::lock_guard<std::mutex> lock(prediction_mutex_);
        predictor_->discardBefore(*watermark);
    }
}

/// 按输入顺序运行核心估计并完成停止排空。
void OdometryNode::work() {
    try {
        DualInput merge(input_limits_.maximum_lidar_points);
        if (config_.duet.adaptive())
            adaptive_input_.emplace(input_limits_.maximum_lidar_points, secondary_timeout_,
                                    secondary_recovery_packets_);
        bool received_input = false;
        while (auto event = queue_->take()) {
            received_input = true;
            if (const auto* imu = std::get_if<Imu>(&*event)) {
                odometry_->addImu(*imu);
                if (adaptive_input_) {
                    auto ready = adaptive_input_->onImu(imu->time);
                    if (!ready.empty()) odometry_->addScan(std::move(ready));
                }
            } else {
                auto scan=std::move(std::get<Scan>(*event));
                if (config_.duet.enabled) {
                    if (adaptive_input_)
                        scan = adaptive_input_->push(std::move(scan), odometry_->initialized(),
                                                     odometry_->posteriorWatermark());
                    else scan = merge.pushForOdometry(std::move(scan), odometry_->initialized(),
                                                       odometry_->posteriorWatermark());
                }
                if(!scan.empty()) odometry_->addScan(std::move(scan));
            }
            collect();
        }
        if (!queue_->failed()) {
            if (adaptive_input_) {
                auto tail = adaptive_input_->drain();
                if (!tail.empty()) odometry_->addScan(std::move(tail));
            }
            collect(true);
            if(config_.duet.enabled && merge.size()) RCLCPP_WARN(get_logger(),"duet EOF: %zu points outside common LiDAR coverage",merge.size());
        }
        // 等待启动或尚无数据时，正常停止不属于初始化失败。
        if (!queue_->failed() && received_input && !odometry_->initialized())
            fail("initialization incomplete: " + odometry_->initializationStatus().reason);
    } catch (const InputDiscontinuity& error) {
        interruptInput(std::string("odometry input interrupted: ") + error.what());
    } catch (const std::exception& error) {
        fail(std::string("odometry processing failed: ") + error.what());
    }
    stopSmoother();
    queue_->finish();
    finished_.set_value();
}

/// 发布主里程计及对应坐标变换。
void OdometryNode::publish(const Estimate& estimate, const Vec3& angular_velocity) {
    const auto odometry = outputOdometry(estimate, angular_velocity);
    auto raw = odometry;
    if (config_.duet.smooth() && !config_.duet.adaptive()) raw.header.frame_id = "duet_raw_odom";
    odom_pub_->publish(raw);
    zlio::msg::FrontendOdometry message;
    message.instance_id = reset_cache_.frontendInstanceId();
    message.epoch = epoch_;
    message.odometry = odometry;
    if (config_.duet.smooth() && !config_.duet.adaptive()) {
        const Pose correction = currentCorrection();
        if (broadcaster_) {
            geometry_msgs::msg::TransformStamped tf;
            tf.header = odometry.header;
            tf.child_frame_id = "duet_raw_odom";
            tf.transform.translation.x = correction.position.x();
            tf.transform.translation.y = correction.position.y();
            tf.transform.translation.z = correction.position.z();
            tf.transform.rotation.x = correction.rotation.x();
            tf.transform.rotation.y = correction.rotation.y();
            tf.transform.rotation.z = correction.rotation.z();
            tf.transform.rotation.w = correction.rotation.w();
            broadcaster_->sendTransform(tf);
        }
        auto& msg = message.odometry.pose;
        const Pose aligned{correction.rotation*estimate.state.pose.rotation,correction.apply(estimate.state.pose.position)};
        msg.pose.position.x=aligned.position.x(); msg.pose.position.y=aligned.position.y(); msg.pose.position.z=aligned.position.z();
        msg.pose.orientation.x=aligned.rotation.x(); msg.pose.orientation.y=aligned.rotation.y();
        msg.pose.orientation.z=aligned.rotation.z(); msg.pose.orientation.w=aligned.rotation.w();
        Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>> cov(msg.covariance.data());
        Mat6 A = Mat6::Zero();
        A.topLeftCorner<3,3>() = A.bottomRightCorner<3,3>() = correction.rotation.toRotationMatrix();
        cov = (A*cov*A.transpose()).eval();
    }
    prediction_pub_->publish(message);
    if (broadcaster_) {
        geometry_msgs::msg::TransformStamped transform;
        transform.header = raw.header;
        transform.child_frame_id = frames_.body;
        transform.transform.translation.x = odometry.pose.pose.position.x;
        transform.transform.translation.y = odometry.pose.pose.position.y;
        transform.transform.translation.z = odometry.pose.pose.position.z;
        transform.transform.rotation = odometry.pose.pose.orientation;
        broadcaster_->sendTransform(transform);
    }
}

/// 发布当前会话身份，通知失败不改变已经完成的重置终态。
void OdometryNode::publishSession() {
    zlio::msg::FrontendSession message;
    message.instance_id = reset_cache_.frontendInstanceId();
    message.epoch = epoch_;
    message.reset_required = reset_required_;
    message.failed = input_failed_;
    try {
        session_pub_->publish(message);
    } catch (const std::exception& error) {
        // 通知失败不能把已经完成的幂等 reset 改写为另一个终态。
        RCLCPP_ERROR(get_logger(), "session notification failed: %s", error.what());
    }
}

/// 执行幂等重置；先构造替代对象，再关闭旧准入、清空队列并切换代次。
void OdometryNode::reset(const zlio::srv::ResetFrontend::Request& request,
                         zlio::srv::ResetFrontend::Response& response) {
    using Cache = zlio::ResetTransactionCache;
    using Response = zlio::srv::ResetFrontend::Response;
    if (reset_cache_.begin(request, &response) != Cache::BeginResult::Execute)
        return;
    bool touched = false;
    try {
        if (request.target_epoch <= epoch_) {
            reset_cache_.finish(request, Response::REJECTED, "target_epoch must advance",
                                &response);
            return;
        }
        auto prepared = prepareInput();
        const bool stopped =
            finished_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
        touched = true;
        closeInput(InputQueue::CloseMode::Drain);
        const Estimate previous = odometry_->estimate();
        const std::uint64_t source_epoch = epoch_;
        Response result;
        result.outcome = Response::COMPLETED;
        // 停止或失败期间没有完整输入；仅为持续运行且双方历史完整的会话保留运动状态。
        const bool warm = reset_mode_ == "warm" && !stopped && !queue_->failed() &&
                          predictor_->canReset(previous.state.time) && odometry_->resetWarm();
        if (warm) {
            predictor_->reset(odometry_->estimate(), odometry_->gravity());
            State before = previous.state, after = odometry_->estimate().state;
            if (base_output_) {
                before.pose = base_output_->pose(before.pose);
                base_output_->initialize(after.pose);
                after.pose = base_output_->pose(after.pose);
            }
            setResetBoundary(result, source_epoch, before, after);
        } else {
            odometry_ = std::move(prepared.odometry);
            predictor_ = std::move(prepared.predictor);
        }
        queue_ = std::move(prepared.queue);
        epoch_ = request.target_epoch;
        sequence_ = 0;
        has_posterior_ = warm;
        startInput();
        result.message =
            warm ? "ZLIO warm reset; velocity, gravity and biases preserved in the new odom frame"
                 : "ZLIO cold-start session activated";
        reset_cache_.finish(request, std::move(result), &response);
        publishSession();
    } catch (const std::exception& e) {
        if (touched) {
            epoch_ = request.target_epoch;
            reset_required_ = false;
            markInputFailed();
        }
        reset_cache_.finish(request, touched ? Response::INDETERMINATE : Response::REJECTED,
                            e.what(), &response);
        if (touched)
            publishSession();
    }
}

}  // namespace zlio::ros
