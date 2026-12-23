#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <random>
#include <thread>

#include <hector_testing_utils/hector_testing_utils.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <hector_worldmodel_msgs/srv/get_distance_to_obstacle.hpp>
#include <moveit/occupancy_map_monitor/occupancy_map_monitor.hpp>
#include <octomap_msgs/conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <simple_pointcloud_octomap_updater/simple_pointcloud_octomap_updater.hpp>
#if __has_include( <tf2_ros/buffer.hpp>) // Lyrical and newer
  #include <tf2_ros/buffer.hpp>
  #include <tf2_ros/static_transform_broadcaster.hpp>
  #include <tf2_ros/transform_broadcaster.hpp>
#else
  #include <tf2_ros/buffer.h>
  #include <tf2_ros/static_transform_broadcaster.h>
  #include <tf2_ros/transform_broadcaster.h>
#endif
#include <visualization_msgs/msg/marker.hpp>

using namespace std::chrono_literals;

namespace
{
sensor_msgs::msg::PointCloud2 make_point_cloud( const std::string &frame_id,
                                                const rclcpp::Time &stamp,
                                                const std::vector<geometry_msgs::msg::Point> &points )
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.height = 1;
  msg.width = static_cast<uint32_t>( points.size() );

  sensor_msgs::PointCloud2Modifier modifier( msg );
  modifier.setPointCloud2FieldsByString( 1, "xyz" );
  modifier.resize( points.size() );

  sensor_msgs::PointCloud2Iterator<float> iter_x( msg, "x" );
  sensor_msgs::PointCloud2Iterator<float> iter_y( msg, "y" );
  sensor_msgs::PointCloud2Iterator<float> iter_z( msg, "z" );
  for ( const auto &pt : points ) {
    *iter_x = pt.x;
    *iter_y = pt.y;
    *iter_z = pt.z;
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }

  return msg;
}

class SimpleOctomapUpdaterFixture : public hector_testing_utils::HectorTestFixture
{
protected:
  void SetUp() override
  {
    HectorTestFixture::SetUp();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>( tester_node_->get_clock() );
    monitor_ = std::make_unique<occupancy_map_monitor::OccupancyMapMonitor>(
        tester_node_, tf_buffer_, "map", 0.1 );
    updater_ = std::make_shared<occupancy_map_monitor::SimplePointCloudOctomapUpdater>();
    updater_->setMonitor( monitor_.get() );
    updater_->setTransformCacheCallback(
        []( const std::string &, const rclcpp::Time &,
            occupancy_map_monitor::ShapeTransformCache & ) { return true; } );
    updater_->initialize( tester_node_ );
  }

  void TearDown() override
  {
    if ( updater_ ) {
      updater_->stop();
    }
    updater_.reset();
    monitor_.reset();
    tf_buffer_.reset();

    HectorTestFixture::TearDown();
  }

  template<typename T>
  void declare_or_set_param( const std::string &name, const T &value )
  {
    if ( !tester_node_->has_parameter( name ) ) {
      tester_node_->declare_parameter<T>( name, value );
    } else {
      tester_node_->set_parameter( rclcpp::Parameter( name, value ) );
    }
  }

  void configure_params( const std::string &name_space, const std::string &topic,
                         bool publish_service, int point_subsample = 1, double min_range = 0.0,
                         double max_range = 5.0, double max_update_rate = 0.0 )
  {
    declare_or_set_param( name_space + ".point_cloud_topic", topic );
    declare_or_set_param( name_space + ".point_subsample", point_subsample );
    declare_or_set_param( name_space + ".max_update_rate", max_update_rate );
    declare_or_set_param( name_space + ".min_range", min_range );
    declare_or_set_param( name_space + ".max_range", max_range );
    declare_or_set_param( name_space + ".tf_timeout", 0.1 );
    declare_or_set_param( name_space + ".publish_distance_service", publish_service );
  }

  bool has_node( const octomap::point3d &point ) const
  {
    auto tree = monitor_->getOcTreePtr();
    tree->lockRead();
    auto *node = tree->search( point );
    tree->unlockRead();
    return node != nullptr;
  }

  bool is_occupied( const octomap::point3d &point ) const
  {
    auto tree = monitor_->getOcTreePtr();
    tree->lockRead();
    auto *node = tree->search( point );
    const bool occupied = node && tree->isNodeOccupied( node );
    tree->unlockRead();
    return occupied;
  }

  void spin_for( std::chrono::nanoseconds duration )
  {
    executor_->spin_until( []() { return false; }, duration );
  }

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<occupancy_map_monitor::OccupancyMapMonitor> monitor_;
  std::shared_ptr<occupancy_map_monitor::SimplePointCloudOctomapUpdater> updater_;
};
} // namespace

TEST_F( SimpleOctomapUpdaterFixture, SetParamsSuccedsWithAllRequiredParams )
{
  const std::string name_space = "simple_octomap";
  declare_or_set_param( name_space + ".point_cloud_topic", "/test_cloud" );
  declare_or_set_param( name_space + ".max_update_rate", 0.0 );
  declare_or_set_param( name_space + ".min_range", 0.0 );
  declare_or_set_param( name_space + ".max_range", 5.0 );
  declare_or_set_param( name_space + ".point_subsample", 1 );
  EXPECT_TRUE( updater_->setParams( name_space ) );
}

TEST_F( SimpleOctomapUpdaterFixture, SetParamsFailsWithMissingRequiredParams )
{
  const std::string name_space = "simple_octomap";
  declare_or_set_param( name_space + ".max_update_rate", 0.0 );
  declare_or_set_param( name_space + ".min_range", 0.0 );
  declare_or_set_param( name_space + ".max_range", 5.0 );
  declare_or_set_param( name_space + ".point_subsample", 1 );
  EXPECT_FALSE( updater_->setParams( name_space ) );
}

TEST_F( SimpleOctomapUpdaterFixture, PointCloudMarksOccupiedCell )
{
  const std::string name_space = "simple_octomap";
  const std::string topic = "/test_cloud";
  configure_params( name_space, topic, false );
  ASSERT_TRUE( updater_->setParams( name_space ) );
  updater_->start();

  auto pub = tester_node_->create_test_publisher<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS() );
  ASSERT_TRUE( pub->wait_for_subscription( *executor_, 5s ) );

  geometry_msgs::msg::Point point;
  point.x = 1.0;
  point.y = 0.0;
  point.z = 0.0;

  pub->publish( make_point_cloud( "map", tester_node_->now(), { point } ) );

  EXPECT_TRUE( executor_->spin_until(
      [this]() { return is_occupied( octomap::point3d( 1.0F, 0.0F, 0.0F ) ); }, 5s ) );
}

TEST_F( SimpleOctomapUpdaterFixture, MinRangeSkipsPoints )
{
  const std::string name_space = "simple_octomap";
  const std::string topic = "/test_cloud";
  configure_params( name_space, topic, false, 1, 0.5, 5.0, 0.0 );
  ASSERT_TRUE( updater_->setParams( name_space ) );
  updater_->start();

  auto pub = tester_node_->create_test_publisher<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS() );
  ASSERT_TRUE( pub->wait_for_subscription( *executor_, 5s ) );

  geometry_msgs::msg::Point point;
  point.x = 0.1;
  point.y = 0.0;
  point.z = 0.0;

  pub->publish( make_point_cloud( "map", tester_node_->now(), { point } ) );
  spin_for( 300ms );

  EXPECT_FALSE( has_node( octomap::point3d( 0.1F, 0.0F, 0.0F ) ) );
}

TEST_F( SimpleOctomapUpdaterFixture, PointSubsampleSkipsEveryOtherPoint )
{
  const std::string name_space = "simple_octomap";
  const std::string topic = "/test_cloud";
  configure_params( name_space, topic, false, 2, 0.0, 5.0, 0.0 );
  ASSERT_TRUE( updater_->setParams( name_space ) );
  updater_->start();

  auto pub = tester_node_->create_test_publisher<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS() );
  ASSERT_TRUE( pub->wait_for_subscription( *executor_, 5s ) );

  geometry_msgs::msg::Point first_point;
  first_point.x = 1.0;
  first_point.y = 0.0;
  first_point.z = 0.0;

  geometry_msgs::msg::Point second_point;
  second_point.x = 2.0;
  second_point.y = 0.0;
  second_point.z = 0.0;

  pub->publish( make_point_cloud( "map", tester_node_->now(), { first_point, second_point } ) );

  EXPECT_TRUE( executor_->spin_until(
      [this]() { return is_occupied( octomap::point3d( 1.0F, 0.0F, 0.0F ) ); }, 5s ) );
  EXPECT_FALSE( has_node( octomap::point3d( 2.0F, 0.0F, 0.0F ) ) );
}

TEST_F( SimpleOctomapUpdaterFixture, DistanceServiceReturnsNoHitAndMarker )
{
  using Service = hector_worldmodel_msgs::srv::GetDistanceToObstacle;

  const std::string name_space = "simple_octomap";
  const std::string topic = "/test_cloud";
  configure_params( name_space, topic, true );
  ASSERT_TRUE( updater_->setParams( name_space ) );

  auto client = tester_node_->create_test_client<Service>( "get_distance_to_obstacle" );
  auto marker_sub = tester_node_->create_test_subscription<visualization_msgs::msg::Marker>(
      "distance_ray_marker" );
  ASSERT_TRUE( tester_node_->wait_for_all_connections( *executor_, 5s ) );

  auto request = std::make_shared<Service::Request>();
  request->point.header.frame_id = "map";
  request->point.header.stamp = tester_node_->now();
  request->point.point.x = 1.0;
  request->point.point.y = 0.0;
  request->point.point.z = 0.0;

  marker_sub->reset();

  auto response = hector_testing_utils::call_service<Service>( client->get(), request, *executor_ );
  ASSERT_NE( response, nullptr );
  EXPECT_TRUE( std::isinf( response->distance ) );
  EXPECT_EQ( response->end_point.header.frame_id, "map" );
  // msg either arrives during service or spin after
  ASSERT_TRUE( marker_sub->has_new_message( 0 ) || marker_sub->wait_for_message( *executor_, 5s ) );
  auto marker = marker_sub->last_message();
  ASSERT_TRUE( marker.has_value() );
  EXPECT_EQ( marker->ns, "get_distance_to_obstacle" );
  ASSERT_EQ( marker->points.size(), 2u );
}

TEST_F( SimpleOctomapUpdaterFixture, DistanceServiceHitsOccupiedCell )
{
  using Service = hector_worldmodel_msgs::srv::GetDistanceToObstacle;

  const std::string name_space = "simple_octomap";
  const std::string topic = "/test_cloud";
  configure_params( name_space, topic, true );
  ASSERT_TRUE( updater_->setParams( name_space ) );
  updater_->start();

  auto pub = tester_node_->create_test_publisher<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS() );
  auto client = tester_node_->create_test_client<Service>( "get_distance_to_obstacle" );
  auto marker_sub = tester_node_->create_test_subscription<visualization_msgs::msg::Marker>(
      "distance_ray_marker", rclcpp::QoS( 10 ) );
  ASSERT_TRUE( tester_node_->wait_for_all_connections( *executor_, 5s ) );
  ASSERT_TRUE( marker_sub->is_connected() );
  geometry_msgs::msg::Point point;
  point.x = 1.0;
  point.y = 0.0;
  point.z = 0.0;

  pub->publish( make_point_cloud( "map", tester_node_->now(), { point } ) );
  ASSERT_TRUE( executor_->spin_until(
      [this]() { return is_occupied( octomap::point3d( 1.0F, 0.0F, 0.0F ) ); }, 5s ) );

  auto request = std::make_shared<Service::Request>();
  request->point.header.frame_id = "map";
  request->point.header.stamp = tester_node_->now();
  request->point.point.x = 1.0;
  request->point.point.y = 0.0;
  request->point.point.z = 0.0;

  marker_sub->reset();
  auto response = hector_testing_utils::call_service<Service>( client->get(), request, *executor_ );
  ASSERT_NE( response, nullptr );
  EXPECT_GT( response->distance, 0.0 );
  EXPECT_NEAR( response->distance, 1.0, 0.2 );
  EXPECT_EQ( response->end_point.header.frame_id, "map" );
  EXPECT_NEAR( response->end_point.point.x, 1.0, 0.2 );

  ASSERT_TRUE( marker_sub->has_new_message( 0 ) || marker_sub->wait_for_message( *executor_, 5s ) );
  auto marker = marker_sub->last_message();
  ASSERT_TRUE( marker.has_value() );
  EXPECT_EQ( marker->ns, "get_distance_to_obstacle" );
  ASSERT_EQ( marker->points.size(), 2u );
}

TEST_F( SimpleOctomapUpdaterFixture, DistanceServiceRateLimitsTransformErrors )
{
  using Service = hector_worldmodel_msgs::srv::GetDistanceToObstacle;

  const std::string name_space = "simple_octomap";
  configure_params( name_space, "/test_cloud", true );
  ASSERT_TRUE( updater_->setParams( name_space ) );
  auto client = tester_node_->create_test_client<Service>( "get_distance_to_obstacle" );
  ASSERT_TRUE( tester_node_->wait_for_all_connections( *executor_, 5s ) );

  hector_testing_utils::LogCapture logs;
  auto request = std::make_shared<Service::Request>();
  request->point.header.frame_id = "unknown_frame";
  request->point.point.x = 1.0;
  for ( int i = 0; i < 3; ++i ) {
    const auto response =
        hector_testing_utils::call_service<Service>( client->get(), request, *executor_ );
    ASSERT_NE( response, nullptr );
    EXPECT_EQ( response->distance, -1.0 );
  }
  int errors = 0;
  for ( const auto &log : logs.get_logs() )
    errors += log.message.find( "Transform error" ) != std::string::npos;
  EXPECT_LE( errors, 1 );
}

// A cloud callback may change the tree in another thread while the ray is cast
TEST_F( SimpleOctomapUpdaterFixture, DistanceServiceWaitsForTheTreeLock )
{
  using Service = hector_worldmodel_msgs::srv::GetDistanceToObstacle;

  const std::string name_space = "simple_octomap";
  configure_params( name_space, "/test_cloud", true );
  ASSERT_TRUE( updater_->setParams( name_space ) );
  auto client = tester_node_->create_test_client<Service>( "get_distance_to_obstacle" );
  ASSERT_TRUE( tester_node_->wait_for_all_connections( *executor_, 5s ) );

  std::atomic<bool> locked{ false }, released{ false };
  std::thread writer( [&]() {
    auto tree = monitor_->getOcTreePtr();
    tree->lockWrite();
    locked = true;
    std::this_thread::sleep_for( 300ms );
    released = true;
    tree->unlockWrite();
  } );
  while ( !locked ) std::this_thread::sleep_for( 1ms );

  auto request = std::make_shared<Service::Request>();
  request->point.header.frame_id = "map";
  request->point.point.x = 1.0;
  const auto response =
      hector_testing_utils::call_service<Service>( client->get(), request, *executor_ );
  EXPECT_TRUE( released );
  writer.join();
  EXPECT_NE( response, nullptr );
}

TEST_F( SimpleOctomapUpdaterFixture, LocalOctomapPublishedByOnlyOneInstance )
{
  // two updater instances (as with two configured sensors) must not both publish the shared map
  const std::string ns_front = "front_sensor";
  const std::string ns_back = "back_sensor";
  for ( const auto &ns : { ns_front, ns_back } ) {
    configure_params( ns, "/test_cloud_" + ns, false );
    declare_or_set_param( ns + ".local_viz.frequency", 10.0 );
    declare_or_set_param( ns + ".local_viz.robot_frame", std::string( "map" ) );
  }
  ASSERT_TRUE( updater_->setParams( ns_front ) );

  auto second_updater = std::make_shared<occupancy_map_monitor::SimplePointCloudOctomapUpdater>();
  second_updater->setMonitor( monitor_.get() );
  second_updater->setTransformCacheCallback(
      []( const std::string &, const rclcpp::Time &,
          occupancy_map_monitor::ShapeTransformCache & ) { return true; } );
  second_updater->initialize( tester_node_ );
  ASSERT_TRUE( second_updater->setParams( ns_back ) );

  spin_for( 300ms );
  EXPECT_EQ( tester_node_->count_publishers( "local_octomap" ), 1u );

  second_updater->stop();
}

// The tf message filter hands over a cloud that waited for its transform in the tf listener thread,
// while a cloud that needs no wait is processed in the executor. Run under ThreadSanitizer to bite.
TEST_F( SimpleOctomapUpdaterFixture, CloudsFromTheTfThreadAndTheExecutorAreIntegrated )
{
  const std::string name_space = "simple_octomap";
  const std::string topic = "/test_cloud";
  configure_params( name_space, topic, false );
  ASSERT_TRUE( updater_->setParams( name_space ) );
  updater_->start();

  auto pub =
      tester_node_->create_publisher<sensor_msgs::msg::PointCloud2>( topic, rclcpp::SensorDataQoS() );
  tf2_ros::TransformBroadcaster broadcaster( tester_node_ );
  ASSERT_TRUE( executor_->spin_until( [&]() { return pub->get_subscription_count() > 0; }, 5s ) );

  std::vector<geometry_msgs::msg::Point> points;
  for ( int i = 0; i < 2000; ++i ) {
    geometry_msgs::msg::Point point;
    point.x = 2.0 * std::cos( 0.01 * i );
    point.y = 2.0 * std::sin( 0.01 * i );
    point.z = 0.001 * i;
    points.push_back( point );
  }

  std::atomic<bool> done{ false };
  std::thread feeder( [&]() {
    const rclcpp::Time start = tester_node_->now();
    for ( int i = 0; i < 200; ++i ) {
      // The transform lags two clouds behind, so the filter holds each sensor cloud until it arrives
      const rclcpp::Time stamp = start + rclcpp::Duration( i * 10ms );
      pub->publish( make_point_cloud( "sensor", stamp, points ) );
      pub->publish( make_point_cloud( "map", stamp, points ) );
      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = stamp - rclcpp::Duration( 20ms );
      transform.header.frame_id = "map";
      transform.child_frame_id = "sensor";
      transform.transform.translation.z = 1.0;
      transform.transform.rotation.w = 1.0;
      broadcaster.sendTransform( transform );
      std::this_thread::sleep_for( 5ms );
    }
    done = true;
  } );
  executor_->spin_until( [&]() { return done.load(); }, 30s );
  feeder.join();

  EXPECT_TRUE( executor_->spin_until(
      [this]() {
        return is_occupied( octomap::point3d( 2.0F, 0.0F, 0.0F ) ) &&
               is_occupied( octomap::point3d( 2.0F, 0.0F, 1.0F ) );
      },
      5s ) );
}

TEST_F( SimpleOctomapUpdaterFixture, CloudsWaitingLongerThanTheTfQueueAreDroppedWithAWarning )
{
  const std::string name_space = "simple_octomap";
  const std::string topic = "/test_cloud";
  configure_params( name_space, topic, false );
  declare_or_set_param( name_space + ".tf_queue_size", 3 );
  ASSERT_TRUE( updater_->setParams( name_space ) );
  updater_->start();
  auto pub = tester_node_->create_test_publisher<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS() );
  ASSERT_TRUE( tester_node_->wait_for_all_connections( *executor_, 5s ) );

  hector_testing_utils::LogCapture logs;
  geometry_msgs::msg::Point point;
  point.x = 1.0;
  for ( int i = 0; i < 3; ++i ) {
    pub->publish( make_point_cloud( "sensor", tester_node_->now(), { point } ) );
    spin_for( 50ms );
  }
  spin_for( 200ms );
  EXPECT_FALSE( logs.has_log( "Dropping clouds" ) );

  for ( int i = 0; i < 3; ++i ) {
    pub->publish( make_point_cloud( "sensor", tester_node_->now(), { point } ) );
    spin_for( 50ms );
  }
  ASSERT_TRUE( logs.wait_for_log( *executor_, "Dropping clouds of '/test_cloud'", 2s ) );
  int warnings = 0;
  for ( const auto &log : logs.get_logs() )
    warnings += log.message.find( "Dropping clouds" ) != std::string::npos;
  EXPECT_EQ( warnings, 1 );
}

TEST_F( SimpleOctomapUpdaterFixture, TfQueueSizeLetsCloudsWaitForALateTransform )
{
  const std::string name_space = "simple_octomap";
  const std::string topic = "/test_cloud";
  configure_params( name_space, topic, false );
  declare_or_set_param( name_space + ".tf_queue_size", 10 );
  ASSERT_TRUE( updater_->setParams( name_space ) );
  updater_->start();
  auto pub = tester_node_->create_test_publisher<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS() );
  ASSERT_TRUE( tester_node_->wait_for_all_connections( *executor_, 5s ) );

  for ( int i = 0; i < 8; ++i ) {
    geometry_msgs::msg::Point point;
    point.x = 1.5 * std::cos( 0.5 * i );
    point.y = 1.5 * std::sin( 0.5 * i );
    pub->publish( make_point_cloud( "sensor", tester_node_->now(), { point } ) );
    spin_for( 50ms );
  }
  tf2_ros::StaticTransformBroadcaster broadcaster( tester_node_ );
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = tester_node_->now();
  transform.header.frame_id = "map";
  transform.child_frame_id = "sensor";
  transform.transform.rotation.w = 1.0;
  broadcaster.sendTransform( transform );

  EXPECT_TRUE( executor_->spin_until(
      [this]() { return is_occupied( octomap::point3d( 1.5F, 0.0F, 0.0F ) ); }, 5s ) );
}

TEST( LocalOctomapHelpers, CollectOccupiedLeavesRespectsBoxAndOccupancy )
{
  octomap::OcTree tree( 0.1 );
  tree.updateNode( octomap::point3d( 1.0F, 0.0F, 0.0F ), true );  // occupied, inside box
  tree.updateNode( octomap::point3d( 10.0F, 0.0F, 0.0F ), true ); // occupied, outside box
  tree.updateNode( octomap::point3d( 0.5F, 0.0F, 0.0F ), false ); // free, inside box

  const auto boxes = occupancy_map_monitor::collectOccupiedLeavesBBX(
      tree, octomap::point3d( -2.0F, -2.0F, -2.0F ), octomap::point3d( 2.0F, 2.0F, 2.0F ) );

  ASSERT_EQ( boxes.size(), 1u );
  EXPECT_NEAR( boxes[0].center.x(), 1.0, 0.1 );
  EXPECT_NEAR( boxes[0].size, 0.1, 1e-6 );
}

TEST( LocalOctomapHelpers, BuildOccupiedTreeCoarsensResolution )
{
  const std::vector<occupancy_map_monitor::OccupiedBox> boxes = {
      { octomap::point3d( 0.05F, 0.05F, 0.05F ), 0.1 } };

  const auto tree = occupancy_map_monitor::buildOccupiedTree( boxes, 0.2 );

  EXPECT_DOUBLE_EQ( tree->getResolution(), 0.2 );
  auto *node = tree->search( octomap::point3d( 0.05F, 0.05F, 0.05F ) );
  ASSERT_NE( node, nullptr );
  EXPECT_TRUE( tree->isNodeOccupied( node ) );
}

TEST( LocalOctomapHelpers, BuildOccupiedTreeExpandsCoarseLeaves )
{
  // pruned leaf with edge length 0.4 centered at (0.2, 0.2, 0.2), i.e. covering [0, 0.4]^3
  const std::vector<occupancy_map_monitor::OccupiedBox> boxes = {
      { octomap::point3d( 0.2F, 0.2F, 0.2F ), 0.4 } };

  const auto tree = occupancy_map_monitor::buildOccupiedTree( boxes, 0.1 );

  for ( const auto &corner :
        { octomap::point3d( 0.05F, 0.05F, 0.05F ), octomap::point3d( 0.35F, 0.35F, 0.35F ) } ) {
    auto *node = tree->search( corner );
    ASSERT_NE( node, nullptr );
    EXPECT_TRUE( tree->isNodeOccupied( node ) );
  }
  EXPECT_EQ( tree->search( octomap::point3d( 0.45F, 0.05F, 0.05F ) ), nullptr );
}

/* The update with hash sets that CloudCells replaces. */
void update_with_key_sets( octomap::OcTree &tree, const octomap::point3d &origin,
                           const std::vector<octomap::point3d> &points, double max_range )
{
  octomap::KeySet free_cells, occupied_cells, clip_cells;
  octomap::KeyRay key_ray;
  for ( const octomap::point3d &point : points ) {
    const octomap::point3d ray = point - origin;
    if ( ray.norm() > max_range )
      clip_cells.insert( tree.coordToKey( origin + ray.normalized() * max_range ) );
    else
      occupied_cells.insert( tree.coordToKey( point ) );
  }
  for ( const octomap::OcTreeKey &cell : occupied_cells ) {
    if ( tree.computeRayKeys( origin, tree.keyToCoord( cell ), key_ray ) )
      free_cells.insert( key_ray.begin(), key_ray.end() );
  }
  for ( const octomap::OcTreeKey &cell : clip_cells ) {
    free_cells.insert( cell );
    if ( tree.computeRayKeys( origin, tree.keyToCoord( cell ), key_ray ) )
      free_cells.insert( key_ray.begin(), key_ray.end() );
  }
  for ( const octomap::OcTreeKey &cell : occupied_cells ) free_cells.erase( cell );
  for ( const octomap::OcTreeKey &cell : free_cells ) tree.updateNode( cell, false );
  for ( const octomap::OcTreeKey &cell : occupied_cells ) tree.updateNode( cell, true );
}

TEST( CloudCells, BuildsTheSameMapAsKeySets )
{
  const double max_range = 2.0;
  octomap::OcTree expected( 0.05 ), actual( 0.05 );
  occupancy_map_monitor::CloudCells cells;
  std::mt19937 generator( 7 );
  std::uniform_real_distribution<float> noise( -0.03F, 0.03F );
  std::uniform_real_distribution<float> angle( -3.14F, 3.14F );
  /* a box of 3 m around a moving sensor, seen often enough to saturate and prune cells,
   * with an open side so that rays are clipped */
  for ( int cloud = 0; cloud < 40; ++cloud ) {
    const octomap::point3d origin( 0.02F * cloud, 0.3F, 0.1F );
    std::vector<octomap::point3d> points;
    for ( int i = 0; i < 2000; ++i ) {
      const float yaw = angle( generator ), pitch = 0.5F * angle( generator );
      const octomap::point3d direction( std::cos( pitch ) * std::cos( yaw ),
                                        std::cos( pitch ) * std::sin( yaw ), std::sin( pitch ) );
      float distance = 10.0F;
      if ( direction.x() < 0.0F )
        distance = std::min( distance, ( -1.5F - origin.x() ) / direction.x() );
      for ( int axis = 1; axis < 3; ++axis ) {
        if ( direction( axis ) != 0.0F )
          distance =
              std::min( distance, ( std::copysign( 1.5F, direction( axis ) ) - origin( axis ) ) /
                                      direction( axis ) );
      }
      points.push_back( origin + direction * ( distance + noise( generator ) ) );
    }
    update_with_key_sets( expected, origin, points, max_range );

    cells.clear();
    for ( const octomap::point3d &point : points ) {
      const octomap::point3d ray = point - origin;
      if ( ray.norm() > max_range )
        cells.addClipped( actual.coordToKey( origin + ray.normalized() * max_range ) );
      else
        cells.addOccupied( actual.coordToKey( point ) );
    }
    cells.traceRays( actual, origin );
    cells.updateTree( actual );
    ASSERT_TRUE( expected == actual ) << "maps differ after cloud " << cloud;
  }
  /* the scene has to reach the cases that the shortcuts of CloudCells are about */
  size_t occupied = 0, pruned_free = 0;
  for ( auto it = expected.begin_leafs(); it != expected.end_leafs(); ++it ) {
    if ( expected.isNodeOccupied( *it ) )
      ++occupied;
    else if ( it.getDepth() <= 12 && it->getLogOdds() <= expected.getClampingThresMinLog() )
      ++pruned_free;
  }
  EXPECT_GT( occupied, 1000u );
  EXPECT_GT( pruned_free, 0u );
}

TEST_F( SimpleOctomapUpdaterFixture, LocalOctomapPublishesCroppedMap )
{
  const std::string name_space = "simple_octomap";
  const std::string topic = "/test_cloud";
  configure_params( name_space, topic, false );
  declare_or_set_param( name_space + ".local_viz.frequency", 10.0 );
  // Use the map frame as "robot" frame so the TF lookup resolves to identity
  declare_or_set_param( name_space + ".local_viz.robot_frame", std::string( "map" ) );
  declare_or_set_param( name_space + ".local_viz.range_xy", 2.0 );
  declare_or_set_param( name_space + ".local_viz.range_z", 2.0 );
  ASSERT_TRUE( updater_->setParams( name_space ) );
  updater_->start();

  auto pub = tester_node_->create_test_publisher<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS() );
  auto map_sub = tester_node_->create_test_subscription<octomap_msgs::msg::Octomap>(
      "local_octomap", rclcpp::QoS( 1 ) );
  ASSERT_TRUE( pub->wait_for_subscription( *executor_, 5s ) );

  geometry_msgs::msg::Point inside_point;
  inside_point.x = 1.0;
  inside_point.y = 0.0;
  inside_point.z = 0.0;

  geometry_msgs::msg::Point outside_point;
  outside_point.x = 4.0;
  outside_point.y = 0.0;
  outside_point.z = 0.0;

  pub->publish( make_point_cloud( "map", tester_node_->now(), { inside_point, outside_point } ) );
  ASSERT_TRUE( executor_->spin_until(
      [this]() {
        return is_occupied( octomap::point3d( 1.0F, 0.0F, 0.0F ) ) &&
               is_occupied( octomap::point3d( 4.0F, 0.0F, 0.0F ) );
      },
      5s ) );

  // wait for a message published after both cells became occupied
  map_sub->reset();
  ASSERT_TRUE( map_sub->wait_for_message( *executor_, 5s ) );
  auto msg = map_sub->last_message();
  ASSERT_TRUE( msg.has_value() );
  EXPECT_EQ( msg->header.frame_id, "map" );

  const std::unique_ptr<octomap::AbstractOcTree> abstract_tree( octomap_msgs::binaryMsgToMap( *msg ) );
  ASSERT_NE( abstract_tree, nullptr );
  const auto *local_tree = dynamic_cast<octomap::OcTree *>( abstract_tree.get() );
  ASSERT_NE( local_tree, nullptr );

  auto *inside_node = local_tree->search( octomap::point3d( 1.0F, 0.0F, 0.0F ) );
  ASSERT_NE( inside_node, nullptr );
  EXPECT_TRUE( local_tree->isNodeOccupied( inside_node ) );
  // the occupied cell outside the crop box must not be part of the local map
  EXPECT_EQ( local_tree->search( octomap::point3d( 4.0F, 0.0F, 0.0F ) ), nullptr );
}

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  auto result = RUN_ALL_TESTS();
  // Use _exit to avoid rmw_zenoh shutdown crash (context destroyed before service handles)
  _exit( result );
}
