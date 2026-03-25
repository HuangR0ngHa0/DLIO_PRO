/***********************************************************
 *                                                         *
 * Copyright (c)                                           *
 *                                                         *
 * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
 * University of California, Los Angeles                   *
 *                                                         *
 * Authors: Kenny J. Chen, Ryan Nemiroff, Brett T. Lopez   *
 * Contact: {kennyjchen, ryguyn, btlopez}@ucla.edu         *
 *                                                         *
 ***********************************************************/

#include "dlio/dlio.h"
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <deque>
#include <condition_variable>
#include <atomic>
#include <thread>
#include <memory>
#include <map>
#include "dlio/thread_pool.h"


class dlio::OdomNode {

public:
//构造函数和析构函数，构造包括了ros节点句柄的初始化，tf监听器的初始化，参数获取，订阅器和发布器的设置，把状态，imubuffer，滤波器等初始化，获取线程数并配置gicp算法的参数
  OdomNode(ros::NodeHandle node_handle);
  ~OdomNode();
//在终端打印开始运行信息
  void start();

private:

  enum class FaultCode {
    TIME_SYNC_ERROR,
    DT_OUT_OF_BOUNDS,
    STAMP_NOT_MONOTONIC,
    FRAME_MISMATCH,
  };

  struct FaultEvent {
    uint64_t count = 0;
    ros::Time last_trigger_time;
    std::string last_detail;
  };

  enum class HealthState {
    RUN,
    DEGRADED,
  };

  struct State;
  struct ImuMeas;
//rosparam获取yaml参数
  void getParams();

//三大回调函数：点云回调函数、IMU回调函数、任务选择回调函数
  void callbackPointCloud(const sensor_msgs::PointCloud2ConstPtr& pc);
  void callbackImu(const sensor_msgs::Imu::ConstPtr& imu);
  void callbackMission(const std_msgs::Int16& msg);

  void checkLidarHealth(const sensor_msgs::PointCloud2ConstPtr& pc);
  void checkImuHealth(const sensor_msgs::Imu::Ptr& imu);
  void reportFault(FaultCode code,
                   const ros::Time& event_time,
                   const std::string& detail,
                   bool trigger_degrade = true);
  const char* faultCodeToString(FaultCode code) const;
  const char* healthStateToString(HealthState state) const;
  void transitionHealthState(HealthState to_state,
                             const ros::Time& event_time,
                             const std::string& reason,
                             double dt = -1.0);
  void evaluateHealthState(const ros::Time& now_ros);
  void publishHealthState();
  bool isDegradedState();
  void dumpBlackbox(FaultCode code,
                    const ros::Time& event_time,
                    const std::string& detail,
                    uint64_t fault_count_snapshot);

//发布函数：发布位姿、发布点云、发布关键帧

  void publishPose(const ros::TimerEvent& e);
  void printThreadPoolStats(const ros::TimerEvent& e);
  void publishDiagnostics(const ros::TimerEvent& e);
//
  void publishToROS(pcl::PointCloud<PointType>::ConstPtr published_cloud, Eigen::Matrix4f T_cloud);
//发布处理后并转换坐标系后的点云
  void publishCloud(pcl::PointCloud<PointType>::ConstPtr published_cloud, Eigen::Matrix4f T_cloud);
//发布关键帧位姿和点云
  void publishKeyframe(std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
                       pcl::PointCloud<PointType>::ConstPtr> kf, ros::Time timestamp);

//初始化判断函数：判断imu是否收到并完成标定  
  void initializeDLIO();

//点云处理流水线（在initializeDLIO()初始化完成之后）
  void getScanFromROS(const sensor_msgs::PointCloud2ConstPtr& pc); //ros云转pcl云 并确认雷达传感器类型
  void preprocessPoints();//两种实现方法：1.调用deskewPointcloud()和integrateImu()函数进行点云去畸变；2.只利用integrateImu()函数进行坐标系变化。实现任意一种之后可选voxel filter 得到 current_scan
  void setInputSource();
  void deskewPointcloud();
  void initializeInputTarget();
  void getNextPose();

//判断imu_buffer_中是否有满足时间范围的imu测量，并返回对应的迭代器  
  // bool imuMeasFromTimeRange(double start_time, double end_time,
  //                           boost::circular_buffer<ImuMeas>::reverse_iterator& begin_imu_it,
  //                           boost::circular_buffer<ImuMeas>::reverse_iterator& end_imu_it);
//这里不用迭代器了，直接返回一个vector（复制后的结果），保证线程安全，
  bool imuMeasFromTimeRange(double start_time, double end_time,
    std::vector<ImuMeas>& Imu_Windows);

//从 IMU meas 序列做（近似）运动学积分，输出给定时间戳列表对应的 SE(3) 轨迹（每个时间一个 4x4）             
//返回frames（每个点云对应时间的位姿信息）              
  std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
    integrateImu(double start_time, Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                 const std::vector<double>& sorted_timestamps);

  // std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
  //   integrateImuInternal(Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
  //                        const std::vector<double>& sorted_timestamps,
  //                        boost::circular_buffer<ImuMeas>::reverse_iterator begin_imu_it,
  //                        boost::circular_buffer<ImuMeas>::reverse_iterator end_imu_it);
//针对imuMeasFromTimeRange优化的对应修改
  std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
    integrateImuInternal(Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                         const std::vector<double>& sorted_timestamps,
                         const std::vector<ImuMeas>& Imu_Windows);
                          
  void propagateGICP();

  void propagateState();
  void updateState();
//动态调阈值
  void setAdaptiveParams();

  void setKeyframeCloud();

//给自适应参数提供环境尺度/稠密度估计
  void computeMetrics();
  void computeSpaciousness();
  void computeDensity();

  sensor_msgs::Imu::Ptr transformImu(const sensor_msgs::Imu::ConstPtr& imu);

  //子地图关键帧维护
  //更新关键帧
  void updateKeyframes();
  void computeConvexHull();
  void computeConcaveHull();
  void pushSubmapIndices(std::vector<float> dists, int k, std::vector<int> frames);
  //具体的拼接操作函数
  void buildSubmap(State vehicle_state);
  //把更新的关键帧转换坐标系并拼接到子地图中
  void buildKeyframesAndSubmap(State vehicle_state);
  bool scheduleSubmapBuild(const State& vehicle_state, bool wait_until_done);
  void pauseSubmapBuildIfNeeded();

  void debug();

  ros::NodeHandle nh;
  ros::Timer publish_timer;//发布位姿的定时器
  ros::Timer stats_timer_;  // 定期打印线程池统计
  ros::Timer diagnostics_timer_; // diagnostics 周期发布

  // Subscribers
  ros::Subscriber lidar_sub;
  ros::Subscriber imu_sub;
  ros::Subscriber mission_sub;

  // Publishers
  ros::Publisher odom_pub;
  ros::Publisher pose_pub;
  ros::Publisher path_pub;
  ros::Publisher health_state_pub;
  ros::Publisher diagnostics_pub;
  ros::Publisher kf_pose_pub;
  ros::Publisher kf_cloud_pub;
  ros::Publisher deskewed_pub;

  // ROS Msgs
  nav_msgs::Odometry odom_ros;
  geometry_msgs::PoseStamped pose_ros;
  nav_msgs::Path path_ros;
  geometry_msgs::PoseArray kf_pose_ros;

  // ROS Transform listener
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // Static transform broadcaster for extrinsics
  tf2_ros::StaticTransformBroadcaster static_tf_br_;

  // De-duplicate dynamic TF by timestamp (publishToROS runs in detached threads)
  std::atomic<uint64_t> last_dynamic_tf_stamp_ns_{0};

  // Flags
  std::atomic<bool> dlio_initialized;
  std::atomic<bool> first_valid_scan;
  std::atomic<bool> first_imu_received;
  std::atomic<bool> imu_calibrated;
  std::atomic<bool> submap_hasChanged;
  std::atomic<bool> gicp_hasConverged;
  std::atomic<bool> deskew_status;
  std::atomic<int> deskew_size;
  std::atomic<bool> mission_selected;

  // Reusable thread pool for background tasks
  std::unique_ptr<dlio::ThreadPool> thread_pool_; // 主发布池: deskewed + keyframe (2 workers)
  std::unique_ptr<dlio::ThreadPool> obs_pool_;    // 观测池: metrics + debug    (1 worker)
  std::unique_ptr<dlio::ThreadPool> submap_pool_; // 子图池: buildKeyframesAndSubmap (1 worker)
  int publish_worker_count_;
  int publish_queue_capacity_;
  int obs_queue_capacity_;
  int submap_queue_capacity_;
  bool publish_task_drop_oldest_;
  int publish_task_block_timeout_ms_;
  std::mutex path_mutex; // protects path_ros and kf_pose_ros when worker publishes

  std::atomic<bool> submap_build_running_{false};
  std::atomic<bool> submap_build_ready_{true};
  std::mutex submap_done_mutex_;
  std::condition_variable submap_done_cv_;

  // Stage timing metrics (sum in ns + sample count), printed every 30s
  std::atomic<uint64_t> publish_qwait_ns_sum_{0};
  std::atomic<uint64_t> publish_exec_ns_sum_{0};
  std::atomic<uint64_t> publish_e2e_ns_sum_{0};
  std::atomic<uint64_t> publish_samples_{0};

  std::atomic<uint64_t> obs_qwait_ns_sum_{0};
  std::atomic<uint64_t> obs_exec_ns_sum_{0};
  std::atomic<uint64_t> obs_samples_{0};

  std::atomic<uint64_t> submap_qwait_ns_sum_{0};
  std::atomic<uint64_t> submap_exec_ns_sum_{0};
  std::atomic<uint64_t> submap_e2e_ns_sum_{0};
  std::atomic<uint64_t> submap_samples_{0};

  

  // Trajectory
  std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> trajectory;
  double length_traversed;

  // Keyframes
  std::vector<std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
                        pcl::PointCloud<PointType>::ConstPtr>> keyframes;
  std::vector<ros::Time> keyframe_timestamps;
  std::vector<std::shared_ptr<const nano_gicp::CovarianceList>> keyframe_normals;
  std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>> keyframe_transformations;
  std::mutex keyframes_mutex;

  // Sensor Type
  dlio::SensorType sensor;

  // Frames
  std::string odom_frame;
  std::string baselink_frame;
  std::string lidar_frame;
  std::string imu_frame;

//crop 做近场/ROI 裁剪，voxel 做降采样；
//由参数 crop_size_、vf_use_、vf_res_ 控制。
  // Preprocessing
  pcl::CropBox<PointType> crop;
  pcl::VoxelGrid<PointType> voxel;

//输入点云、去畸变后的点云、以及（可选 voxel 后）最终用于 GICP 的 source 点
  // Point Clouds
  pcl::PointCloud<PointType>::ConstPtr original_scan;
  pcl::PointCloud<PointType>::ConstPtr deskewed_scan;
  pcl::PointCloud<PointType>::ConstPtr current_scan;

  // Keyframes
  pcl::PointCloud<PointType>::ConstPtr keyframe_cloud;
  int num_processed_keyframes;

  pcl::ConvexHull<PointType> convex_hull;
  pcl::ConcaveHull<PointType> concave_hull;
  std::vector<int> keyframe_convex;
  std::vector<int> keyframe_concave;

  // Submap
  pcl::PointCloud<PointType>::ConstPtr submap_cloud;
  std::shared_ptr<const nano_gicp::CovarianceList> submap_normals;
  std::shared_ptr<const nanoflann::KdTreeFLANN<PointType>> submap_kdtree;

  std::vector<int> submap_kf_idx_curr;
  std::vector<int> submap_kf_idx_prev;

  bool new_submap_is_ready;
  std::condition_variable submap_build_cv;
  bool main_loop_running;
  std::mutex main_loop_running_mutex;

  // Timestamps
  ros::Time scan_header_stamp;
  double scan_stamp;
  double prev_scan_stamp;
  double scan_dt;
  std::vector<double> comp_times;
  std::vector<double> imu_rates;
  std::vector<double> lidar_rates;

  // S3-2 health checks
  std::map<FaultCode, FaultEvent> fault_events_;
  std::atomic<uint64_t> lidar_frame_count_{0};
  std::atomic<uint64_t> imu_frame_count_{0};
  std::atomic<uint64_t> imu_frames_since_last_lidar_{0};
  double last_lidar_sensor_stamp_sec_ = -1.0;
  double last_imu_sensor_stamp_sec_ = -1.0;
  double imu_dt_min_sec_ = 0.002; // 200Hz IMU 期望 dt≈0.005s，保留合理下界
  double imu_dt_max_sec_ = 0.02;  // 50 Hz
  int imu_dt_low_oob_consecutive_limit_ = 10;
  std::atomic<uint32_t> imu_dt_low_oob_consecutive_{0};
  double time_sync_tolerance_sec_ = 0.05;
  double health_clear_grace_sec_ = 1.0;
  bool degraded_close_metrics_ = true;
  bool degraded_close_debug_ = true;
  bool degraded_close_submap_ = true;
  HealthState health_state_ = HealthState::RUN;
  ros::Time last_fault_time_;
  std::string last_fault_reason_ = "NONE";

  // Lightweight blackbox (fault snapshot)
  bool blackbox_enabled_ = true;
  std::string blackbox_output_dir_ = "blackbox";
  double blackbox_dump_cooldown_sec_ = 5.0;
  ros::Time last_blackbox_dump_time_;
  std::atomic<uint64_t> blackbox_seq_{0};
  std::mutex blackbox_mtx_;

  std::mutex health_mtx_;

  double first_scan_stamp;
  double elapsed_time;

  // GICP
  nano_gicp::NanoGICP<PointType, PointType> gicp;
  nano_gicp::NanoGICP<PointType, PointType> gicp_temp;

//T_prior 来自 IMU 积分（先验），T_corr 来自 GICP（修正），
//最终 T = T_corr * T_prior；这是整个“IMU 先验 + scan-to-map 修正”的关键组合
  // Transformations
  Eigen::Matrix4f T, T_prior, T_corr;
  Eigen::Quaternionf q_final;

  Eigen::Vector3f origin;


//imu和lidar的外参，包含了从baselink到imu和lidar的平移和旋转，以及对应的4x4变换矩阵
  struct Extrinsics {
    struct SE3 {
      Eigen::Vector3f t;
      Eigen::Matrix3f R;
    };
    SE3 baselink2imu;
    SE3 baselink2lidar;
    Eigen::Matrix4f baselink2imu_T;
    Eigen::Matrix4f baselink2lidar_T;
  }; Extrinsics extrinsics;

  // IMU
  ros::Time imu_stamp;
  double first_imu_stamp;
  double prev_imu_stamp;
  double imu_dp, imu_dq_deg;

  struct ImuMeas {
    double stamp;
    double dt; // defined as the difference between the current and the previous measurement
    Eigen::Vector3f ang_vel;
    Eigen::Vector3f lin_accel;
  }; ImuMeas imu_meas;

  boost::circular_buffer<ImuMeas> imu_buffer;
  std::mutex mtx_imu;
  std::condition_variable cv_imu_stamp;

  static bool comparatorImu(ImuMeas m1, ImuMeas m2) {
    return (m1.stamp < m2.stamp);
  };

  // Geometric Observer
  struct Geo {
    bool first_opt_done;
    std::mutex mtx;
    double dp;
    double dq_deg;
    Eigen::Vector3f prev_p;
    Eigen::Quaternionf prev_q;
    Eigen::Vector3f prev_vel;
  }; Geo geo;

  // State Vector
  struct ImuBias {
    Eigen::Vector3f gyro;
    Eigen::Vector3f accel;
  };

  struct Frames {
    Eigen::Vector3f b;
    Eigen::Vector3f w;
  };

  struct Velocity {
    Frames lin;
    Frames ang;
  };

//系统主状态（世界系位置 p、世界系姿态 q、线/角速度（世界与body）以及 IMU bias）；
//publishPose() 直接读它发布；IMU 线程 propagateState() 写它；点云线程 updateState() 用 GICP 结果修正它。
  struct State {
    Eigen::Vector3f p; // position in world frame
    Eigen::Quaternionf q; // orientation in world frame
    Velocity v;
    ImuBias b; // imu biases in body frame
  }; State state;

  

//位姿结构体，包含位置和姿态，分别是世界系位置和世界系姿态。lidarPose 由点云线程更新，imuPose 由IMU线程更新,作为updateState()中状态更新的中间变量，最后融合成state发布出去
  struct Pose {
    Eigen::Vector3f p; // position in world frame
    Eigen::Quaternionf q; // orientation in world frame
  };
  Pose lidarPose;
  Pose imuPose;

  // Metrics
  struct Metrics {
    std::vector<float> spaciousness;
    std::vector<float> density;
  }; Metrics metrics;

  std::string cpu_type;
  std::vector<double> cpu_percents;
  clock_t lastCPU, lastSysCPU, lastUserCPU;
  int numProcessors;

  // Parameters
  std::string version_;
  int num_threads_;

  bool deskew_;

  double gravity_;

  bool adaptive_params_;

  double obs_submap_thresh_;
  double obs_keyframe_thresh_;
  double obs_keyframe_lag_;

  double keyframe_thresh_dist_;
  double keyframe_thresh_rot_;

  int submap_knn_;
  int submap_kcv_;
  int submap_kcc_;
  double submap_concave_alpha_;

  bool densemap_filtered_;
  bool wait_until_move_;

  double crop_size_;

  bool vf_use_;
  double vf_res_;

  bool imu_calibrate_;
  bool calibrate_gyro_;
  bool calibrate_accel_;
  bool gravity_align_;
  double imu_calib_time_;
  int imu_buffer_size_;
  Eigen::Matrix3f imu_accel_sm_;

  int gicp_min_num_points_;
  int gicp_k_correspondences_;
  double gicp_max_corr_dist_;
  int gicp_max_iter_;
  double gicp_transformation_ep_;
  double gicp_rotation_ep_;
  double gicp_init_lambda_factor_;

  double geo_Kp_;
  double geo_Kv_;
  double geo_Kq_;
  double geo_Kab_;
  double geo_Kgb_;
  double geo_abias_max_;
  double geo_gbias_max_;

  //Misc
  bool publish_transforms;
  bool stateHasBeenUpdated;

};
