#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>

#include <pcl/filters/filter.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/centroid.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>

#include <unordered_map>
#include <vector>
#include <limits>
#include <cmath>
#include <algorithm>
#include <mutex>
#include <optional>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class CloudFilterNode : public rclcpp::Node {
public:
  CloudFilterNode() : Node("cloud_filter_node") {
    // === Topics ===
    declare_parameter<std::string>("input_topic",  "/unilidar/cloud");
    declare_parameter<std::string>("output_topic", "/unilidar/cloud_noground");

    // === IMU 對齊（新增） ===
    declare_parameter<bool>("align_gravity", true);            // 將 IMU「上」對齊到 +Z
    declare_parameter<std::string>("imu_topic", "/unilidar/imu");

    // === 方法：clip | gridplane | ransac（延用原鍵名） ===
    declare_parameter<std::string>("method", "gridplane");

    // === 高度硬裁切（延用） ===
    declare_parameter<double>("z_keep_min", -0.50);
    declare_parameter<double>("z_keep_max",  2.50);

    // === Grid-Plane（延用） ===
    declare_parameter<bool>("gp_remove_floor",      false);
    declare_parameter<double>("gp_grid_res",        0.25);
    declare_parameter<int>("gp_cell_min_pts",       20);
    declare_parameter<double>("gp_max_slope_deg",   12.0);
    declare_parameter<double>("gp_max_thickness",   0.08);
    declare_parameter<double>("gp_floor_z_min",    -0.50);
    declare_parameter<double>("gp_floor_z_max",     0.60);

    // === 天花板 RANSAC（延用） ===
    declare_parameter<bool>("ceiling_ransac_enable", false);
    declare_parameter<double>("ceiling_z_min",        1.40);
    declare_parameter<double>("ransac_dist_thresh",   0.02);
    declare_parameter<int>("ransac_max_iterations",    200);
    declare_parameter<double>("ransac_eps_deg",       12.0);

    // === 後處理（延用） ===
    declare_parameter<bool>("sor_enable",         false);
    declare_parameter<int>("sor_mean_k",          24);
    declare_parameter<double>("sor_stddev_mul",   1.0);

    declare_parameter<bool>("cluster_enable",     false);
    declare_parameter<double>("cluster_tolerance",0.15);
    declare_parameter<int>("cluster_min_size",    30);
    declare_parameter<int>("cluster_max_size",    100000);

    // QoS
    auto sub_qos = rclcpp::SensorDataQoS();
    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();

    // Pub/Sub
    std::string in_t, out_t, imu_t;
    get_parameter("input_topic", in_t);
    get_parameter("output_topic", out_t);
    get_parameter("imu_topic", imu_t);

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(out_t, pub_qos);
    sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      in_t, sub_qos, std::bind(&CloudFilterNode::cbCloud, this, std::placeholders::_1));

    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_t, sub_qos,
      std::bind(&CloudFilterNode::cbImu, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "cloud_filter_node ready. input='%s' output='%s' imu='%s'",
                in_t.c_str(), out_t.c_str(), imu_t.c_str());
  }

private:
  // ====== IMU callback：保存「上方向」向量 ======
  void cbImu(const sensor_msgs::msg::Imu::SharedPtr m) {
    // 優先用 linear_acceleration（靜止時 ≈ +9.81 指向機體「上」）
    Eigen::Vector3f a(m->linear_acceleration.x,
                      m->linear_acceleration.y,
                      m->linear_acceleration.z);
    if (std::isfinite(a.x()) && std::isfinite(a.y()) && std::isfinite(a.z())) {
      float n = a.norm();
      if (n > 1e-3f) {
        Eigen::Vector3f up = a / n; // 機體「上」方向
        std::lock_guard<std::mutex> lk(mu_);
        last_up_ = up;
        last_up_stamp_ = m->header.stamp;
        return;
      }
    }
    // 備援：用 orientation（四元數）把 body Z 軸轉到慣性座標
    const auto &q = m->orientation;
    if (std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z)) {
      Eigen::Quaternionf Q(q.w, q.x, q.y, q.z);
      Q.normalize();
      Eigen::Vector3f up = Q * Eigen::Vector3f::UnitZ(); // body 的 +Z 在世界中的方向
      std::lock_guard<std::mutex> lk(mu_);
      last_up_ = up.normalized();
      last_up_stamp_ = m->header.stamp;
    }
  }

  // ====== 將點雲以「IMU 上方向→+Z」做剛體旋轉 ======
  void alignByIMU(pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud) {
    bool enable_align=true; get_parameter("align_gravity", enable_align);
    if (!enable_align || cloud->empty()) return;

    std::optional<Eigen::Vector3f> up_opt;
    {
      std::lock_guard<std::mutex> lk(mu_);
      if (last_up_.has_value()) up_opt = last_up_.value();
    }
    if (!up_opt.has_value()) return; // 尚未收到 IMU

    Eigen::Vector3f up = up_opt.value();
    if (!std::isfinite(up.x()) || !std::isfinite(up.y()) || !std::isfinite(up.z())) return;
    if (up.norm() < 1e-6f) return;

    up.normalize();
    // 目標把「機體上」旋到世界 +Z（只影響 roll/pitch，不動 yaw 的效果）
    Eigen::Quaternionf Q = Eigen::Quaternionf::FromTwoVectors(up, Eigen::Vector3f::UnitZ());
    Eigen::Matrix3f R = Q.toRotationMatrix();

    for (auto &p : cloud->points) {
      Eigen::Vector3f v(p.x, p.y, p.z);
      v = R * v;
      p.x = v.x(); p.y = v.y(); p.z = v.z();
    }
  }

  // ====== 硬裁切 ======
  static pcl::PointCloud<pcl::PointXYZI>::Ptr hardClipZ(
      const pcl::PointCloud<pcl::PointXYZI>::Ptr& in, double zmin, double zmax)
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr out(new pcl::PointCloud<pcl::PointXYZI>);
    out->reserve(in->size());
    for (const auto& p : in->points) if (p.z >= zmin && p.z <= zmax) out->push_back(p);
    return out;
  }

  // ====== Grid-Plane 去地面（沿用你原法） ======
  pcl::PointCloud<pcl::PointXYZI>::Ptr gridPlaneRemoveFloor(
      const pcl::PointCloud<pcl::PointXYZI>::Ptr& in)
  {
    bool   remove_floor;    get_parameter("gp_remove_floor",     remove_floor);
    double res;             get_parameter("gp_grid_res",         res);
    int    cell_min_pts;    get_parameter("gp_cell_min_pts",     cell_min_pts);
    double max_slope_deg;   get_parameter("gp_max_slope_deg",    max_slope_deg);
    double max_thickness;   get_parameter("gp_max_thickness",    max_thickness);
    double floor_z_min;     get_parameter("gp_floor_z_min",      floor_z_min);
    double floor_z_max;     get_parameter("gp_floor_z_max",      floor_z_max);

    if (!remove_floor || in->empty()) return in;

    const double inv_res = 1.0 / std::max(1e-6, res);

    struct KeyHash {
      std::size_t operator()(const std::pair<int,int>& k) const noexcept {
        return (static_cast<uint64_t>(static_cast<uint32_t>(k.first)) << 32)
             ^ (static_cast<uint32_t>(k.second));
      }
    };
    std::unordered_map<std::pair<int,int>, std::vector<int>, KeyHash> buckets;
    buckets.reserve(in->size() / 8 + 1);

    for (int i = 0; i < static_cast<int>(in->size()); ++i) {
      const auto& p = in->points[(size_t)i];
      const int gx = static_cast<int>(std::floor(p.x * inv_res));
      const int gy = static_cast<int>(std::floor(p.y * inv_res));
      buckets[{gx, gy}].push_back(i);
    }

    pcl::PointIndices::Ptr to_remove(new pcl::PointIndices);
    to_remove->indices.reserve(in->size() / 2);

    const double cos_limit = std::cos(max_slope_deg * M_PI / 180.0);

    for (const auto& kv : buckets) {
      const auto& idx = kv.second;
      if (static_cast<int>(idx.size()) < cell_min_pts) continue;

      double zmin =  std::numeric_limits<double>::infinity();
      double zmax = -std::numeric_limits<double>::infinity();
      for (int id : idx) {
        const double z = in->points[(size_t)id].z;
        zmin = std::min(zmin, z); zmax = std::max(zmax, z);
      }
      const double thick = zmax - zmin;
      if (thick > max_thickness) continue;
      if (zmax < floor_z_min || zmin > floor_z_max) continue;

      Eigen::Matrix3f cov; Eigen::Vector4f centroid;
      pcl::computeMeanAndCovarianceMatrix(*in, idx, cov, centroid);
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
      Eigen::Vector3f n = es.eigenvectors().col(0).normalized(); // 法向
      const double cosang = std::abs(n.dot(Eigen::Vector3f::UnitZ()));
      if (cosang >= cos_limit) {
        to_remove->indices.insert(to_remove->indices.end(), idx.begin(), idx.end());
      }
    }

    if (to_remove->indices.empty()) return in;

    pcl::PointCloud<pcl::PointXYZI>::Ptr out(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::ExtractIndices<pcl::PointXYZI> ext;
    ext.setInputCloud(in);
    ext.setIndices(to_remove);
    ext.setNegative(true);
    ext.filter(*out);
    return out;
  }

  // ====== （可選）RANSAC 天花板 ======
  void removeCeilingRANSAC(pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    bool enable; get_parameter("ceiling_ransac_enable", enable);
    if (!enable || cloud->empty()) return;

    double zmin; get_parameter("ceiling_z_min", zmin);
    double dist; get_parameter("ransac_dist_thresh", dist);
    int iters;   get_parameter("ransac_max_iterations", iters);
    double epsd; get_parameter("ransac_eps_deg", epsd);

    std::vector<int> roi; roi.reserve(cloud->size()/2);
    for (int i=0; i<(int)cloud->size(); ++i)
      if (cloud->points[(size_t)i].z >= zmin) roi.push_back(i);
    if (roi.empty()) return;

    pcl::PointCloud<pcl::PointXYZI>::Ptr sub(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::copyPointCloud(*cloud, roi, *sub);

    pcl::SACSegmentation<pcl::PointXYZI> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(iters);
    seg.setDistanceThreshold(dist);

    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coeff(new pcl::ModelCoefficients);
    seg.setInputCloud(sub);
    seg.segment(*inliers, *coeff);
    if (inliers->indices.empty()) return;

    Eigen::Vector3f n(coeff->values[0], coeff->values[1], coeff->values[2]); n.normalize();
    double cosang = std::abs(n.dot(Eigen::Vector3f::UnitZ()));
    if (std::acos(std::min(1.0, std::max(-1.0, cosang))) > epsd * M_PI/180.0) return;

    pcl::PointIndices::Ptr in_orig(new pcl::PointIndices);
    in_orig->indices.reserve(inliers->indices.size());
    for (int i : inliers->indices) if (i>=0 && (size_t)i<roi.size()) in_orig->indices.push_back(roi[(size_t)i]);

    pcl::PointCloud<pcl::PointXYZI>::Ptr out(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::ExtractIndices<pcl::PointXYZI> ext;
    ext.setInputCloud(cloud);
    ext.setIndices(in_orig);
    ext.setNegative(true);
    ext.filter(*out);
    cloud = out;
  }

  // ====== Cloud callback ======
  void cbCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    get_parameter("method", method_);

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *cloud);
    std::vector<int> nan_idx;
    pcl::removeNaNFromPointCloud(*cloud, *cloud, nan_idx);

    double zmin, zmax;
    get_parameter("z_keep_min", zmin);
    get_parameter("z_keep_max", zmax);

    // (0) 先以 IMU 旋正（只消滾俯，保 yaw）
    alignByIMU(cloud);

    // (1) 先硬裁一次
    pcl::PointCloud<pcl::PointXYZI>::Ptr cur = hardClipZ(cloud, zmin, zmax);

    // (2) 主處理
    if (method_ == "gridplane") {
      cur = gridPlaneRemoveFloor(cur);
      removeCeilingRANSAC(cur);
    } else if (method_ == "ransac") {
      removeCeilingRANSAC(cur);
    } // "clip" 就只保留硬裁

    // (3) 後處理
    bool sor_enable; int sor_k; double sor_std;
    get_parameter("sor_enable", sor_enable);
    get_parameter("sor_mean_k", sor_k);
    get_parameter("sor_stddev_mul", sor_std);
    if (sor_enable && cur->size() >= (size_t)std::max(4, sor_k)) {
      pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
      sor.setInputCloud(cur);
      sor.setMeanK(sor_k);
      sor.setStddevMulThresh(sor_std);
      pcl::PointCloud<pcl::PointXYZI>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZI>);
      sor.filter(*tmp);
      cur = tmp;
    }

    bool cl_enable; double tol; int min_sz, max_sz;
    get_parameter("cluster_enable", cl_enable);
    get_parameter("cluster_tolerance", tol);
    get_parameter("cluster_min_size", min_sz);
    get_parameter("cluster_max_size", max_sz);
    if (cl_enable && !cur->empty()) {
      pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZI>);
      tree->setInputCloud(cur);
      std::vector<pcl::PointIndices> clusters;
      pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
      ec.setClusterTolerance(tol);
      ec.setMinClusterSize(std::max(1, min_sz));
      ec.setMaxClusterSize(std::max(min_sz+1, max_sz));
      ec.setSearchMethod(tree); ec.setInputCloud(cur); ec.extract(clusters);

      pcl::PointCloud<pcl::PointXYZI>::Ptr merged(new pcl::PointCloud<pcl::PointXYZI>);
      merged->reserve(cur->size());
      for (const auto& c : clusters)
        if ((int)c.indices.size() >= min_sz)
          for (int idx : c.indices) merged->push_back(cur->points[(size_t)idx]);
      cur = merged;
    }

    // (4) 再硬裁一次，確保邊界
    cur = hardClipZ(cur, zmin, zmax);

    // 出圖（就算空雲也照發）
    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*cur, out);
    out.header = msg->header;
    pub_->publish(out);
  }

  // 成員
  std::string method_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  std::mutex mu_;
  std::optional<Eigen::Vector3f> last_up_;
  builtin_interfaces::msg::Time last_up_stamp_;
};

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudFilterNode>());
  rclcpp::shutdown();
  return 0;
}
