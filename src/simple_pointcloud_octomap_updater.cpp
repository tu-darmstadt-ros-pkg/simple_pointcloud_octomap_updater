/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2011, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: Jon Binney, Ioan Sucan */
/* Modified by Aljoscha Schmidt:
 * - Added GetDistanceToObstacle service.
 * - Removed internal self-filtering (assumes input point cloud is already self-filtered).
 * - Added low-bandwidth local octomap visualization publisher.
 */

#include <cmath>
#include <moveit/occupancy_map_monitor/occupancy_map_monitor.hpp>
#include <moveit/utils/logger.hpp>
#include <octomap_msgs/conversions.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <simple_pointcloud_octomap_updater/simple_pointcloud_octomap_updater.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#if __has_include( <tf2_ros/create_timer_ros.hpp>) // Lyrical and newer
  #include <tf2_ros/create_timer_ros.hpp>
#else
  #include <tf2_ros/create_timer_ros.h>
#endif

#include <map>
#include <memory>
#include <mutex>
#include <type_traits>

namespace occupancy_map_monitor
{
namespace
{
/* One updater instance is created per configured sensor, but all instances of a monitor share
 * the same octomap. Each octomap topic must therefore be published by only one instance, or
 * the identical map would be serialized and sent once per sensor. The first instance to claim
 * a topic wins; claims expire with the node so that a new monitor can claim again. */
bool claimPublisherTopic( const rclcpp::Node::SharedPtr &node, const std::string &topic )
{
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<rclcpp::Node>> claims;
  const std::string key =
      topic.front() == '/' ? topic : std::string( node->get_namespace() ) + "/" + topic;
  std::lock_guard<std::mutex> lock( mutex );
  auto [it, inserted] = claims.try_emplace( key, node );
  if ( inserted )
    return true;
  if ( it->second.lock() )
    return false;
  it->second = node;
  return true;
}

/* Newer message_filters subscribers take an rclcpp::QoS, older ones (Jazzy) only an
 * rmw_qos_profile_t. Templated so that only the branch matching the installed API is compiled. */
template<typename SubscriberT>
std::unique_ptr<SubscriberT> createSensorDataSubscriber( const rclcpp::Node::SharedPtr &node,
                                                         const std::string &topic,
                                                         const rclcpp::SubscriptionOptions &options )
{
  if constexpr ( std::is_constructible_v<SubscriberT, rclcpp::Node::SharedPtr, const std::string &,
                                         rclcpp::QoS, rclcpp::SubscriptionOptions> )
    return std::make_unique<SubscriberT>( node, topic, rclcpp::SensorDataQoS(), options );
  else
    return std::make_unique<SubscriberT>( node, topic, rmw_qos_profile_sensor_data, options );
}
} // namespace

SimplePointCloudOctomapUpdater::SimplePointCloudOctomapUpdater()
    : OccupancyMapUpdater( "PointCloudUpdater" ), min_range_( 0.0 ),
      max_range_( std::numeric_limits<double>::max() ), min_range_sq_( 0.0 ),
      max_range_sq_( std::numeric_limits<double>::infinity() ), point_subsample_( 1 ),
      max_update_rate_( 0 ), point_cloud_subscriber_( nullptr ), point_cloud_filter_( nullptr ),
      logger_( moveit::getLogger( "moveit.ros.pointcloud_octomap_updater" ) )
{
}

bool SimplePointCloudOctomapUpdater::setParams( const std::string &name_space )
{
  // Optional: Namespace (default "")
  node_->get_parameter_or( name_space + ".ns", ns_, std::string() );

  // Optional: Min Range
  node_->get_parameter_or( name_space + ".min_range", min_range_, min_range_ );
  if ( min_range_ < 0.0 ) {
    min_range_ = 0.0;
  }
  min_range_sq_ = min_range_ * min_range_;

  // Optional: Max Range
  node_->get_parameter_or( name_space + ".max_range", max_range_, max_range_ );
  if ( max_range_ < 0.0 ) {
    // Basic sanity check, relationship check happens at end of function
    max_range_ = 0.0;
  }
  max_range_sq_ = max_range_ * max_range_;

  // Required: Point Subsample
  if ( !node_->get_parameter( name_space + ".point_subsample", point_subsample_ ) ) {
    RCLCPP_ERROR( logger_, "Parameter '%s.point_subsample' is required but not found.",
                  name_space.c_str() );
    return false;
  }
  if ( point_subsample_ < 1 ) {
    RCLCPP_WARN( logger_, "Parameter '%s.point_subsample' must be >= 1. Setting to 1.",
                 name_space.c_str() );
    point_subsample_ = 1;
  }

  // Required: Max Update Rate
  if ( !node_->get_parameter( name_space + ".max_update_rate", max_update_rate_ ) ) {
    RCLCPP_ERROR( logger_, "Parameter '%s.max_update_rate' is required but not found.",
                  name_space.c_str() );
    return false;
  }
  if ( max_update_rate_ < 0.0 ) {
    RCLCPP_WARN( logger_, "Parameter '%s.max_update_rate' must be >= 0.0. Setting to 0.0.",
                 name_space.c_str() );
    max_update_rate_ = 0.0;
  }

  // Required: Point Cloud Topic
  if ( !node_->get_parameter( name_space + ".point_cloud_topic", point_cloud_topic_ ) ) {
    RCLCPP_ERROR( logger_, "Parameter '%s.point_cloud_topic' is required but not found.",
                  name_space.c_str() );
    return false;
  }

  // Optional: TF Timeout
  node_->get_parameter_or( name_space + ".tf_timeout", tf_timeout_, tf_timeout_ );
  if ( tf_timeout_ < 0.0 ) {
    tf_timeout_ = 0.0;
  }

  // Optional: TF Queue Size
  node_->get_parameter_or( name_space + ".tf_queue_size", tf_queue_size_, tf_queue_size_ );
  if ( tf_queue_size_ < 1 ) {
    tf_queue_size_ = 1;
  }

  // Optional: Publish Distance Service
  node_->get_parameter_or( name_space + ".publish_distance_service", publish_service_, false );

  /* Global Octomap Visualization Parameters (full map) */
  node_->get_parameter_or( name_space + ".global_viz.frequency", global_viz_frequency_, 0.0 );
  node_->get_parameter_or( name_space + ".global_viz.topic", global_viz_topic_,
                           std::string( "global_octomap" ) );
  if ( global_viz_frequency_ < 0.0 ) {
    global_viz_frequency_ = 0.0;
  }
  if ( node_->has_parameter( name_space + ".publish_frequency" ) ||
       node_->has_parameter( name_space + ".octomap_topic" ) ) {
    RCLCPP_WARN( logger_,
                 "Parameters '%s.publish_frequency' and '%s.octomap_topic' are deprecated and "
                 "ignored. Use '%s.global_viz.frequency' and '%s.global_viz.topic' instead.",
                 name_space.c_str(), name_space.c_str(), name_space.c_str(), name_space.c_str() );
  }

  /* Local Octomap Visualization Parameters */
  node_->get_parameter_or( name_space + ".local_viz.frequency", local_viz_frequency_,
                           local_viz_frequency_ );
  node_->get_parameter_or( name_space + ".local_viz.topic", local_viz_topic_, local_viz_topic_ );
  node_->get_parameter_or( name_space + ".local_viz.robot_frame", local_viz_robot_frame_,
                           local_viz_robot_frame_ );
  node_->get_parameter_or( name_space + ".local_viz.range_xy", local_viz_range_xy_,
                           local_viz_range_xy_ );
  node_->get_parameter_or( name_space + ".local_viz.range_z", local_viz_range_z_, local_viz_range_z_ );
  node_->get_parameter_or( name_space + ".local_viz.resolution", local_viz_resolution_,
                           local_viz_resolution_ );
  if ( local_viz_frequency_ < 0.0 ) {
    local_viz_frequency_ = 0.0;
  }
  if ( local_viz_resolution_ < 0.0 ) {
    local_viz_resolution_ = 0.0;
  }
  if ( local_viz_range_xy_ <= 0.0 || local_viz_range_z_ <= 0.0 ) {
    RCLCPP_WARN( logger_,
                 "Parameters '%s.local_viz.range_xy' and '%s.local_viz.range_z' must be > 0. "
                 "Disabling local octomap visualization.",
                 name_space.c_str(), name_space.c_str() );
    local_viz_frequency_ = 0.0;
  }

  if ( min_range_sq_ >= max_range_sq_ ) {
    min_range_sq_ = 0.0;
    max_range_sq_ = std::numeric_limits<double>::infinity();
  }

  /* Create publishers/timers here (not in initialize()) because MoveIt calls initialize()
   * before setParams(), so the parameters above are not available earlier. Publishers are
   * only created when enabled and only in the first instance that claims the topic. */
  if ( global_viz_frequency_ > 0.0 ) {
    if ( global_viz_pub_ || claimPublisherTopic( node_, global_viz_topic_ ) ) {
      if ( !global_viz_pub_ ) {
        global_viz_pub_ = node_->create_publisher<octomap_msgs::msg::Octomap>( global_viz_topic_, 1 );
      }
      global_viz_timer_ = node_->create_wall_timer(
          std::chrono::duration<double>( 1.0 / global_viz_frequency_ ),
          std::bind( &SimplePointCloudOctomapUpdater::publishOctomap, this ) );
    } else {
      RCLCPP_INFO( logger_,
                   "Octomap topic '%s' is already published by another updater instance, "
                   "not publishing it again from '%s'.",
                   global_viz_topic_.c_str(), name_space.c_str() );
    }
  }

  if ( local_viz_frequency_ > 0.0 ) {
    if ( local_viz_pub_ || claimPublisherTopic( node_, local_viz_topic_ ) ) {
      if ( !local_viz_pub_ ) {
        local_viz_pub_ = node_->create_publisher<octomap_msgs::msg::Octomap>( local_viz_topic_, 1 );
      }
      local_viz_timer_ = node_->create_wall_timer(
          std::chrono::duration<double>( 1.0 / local_viz_frequency_ ),
          std::bind( &SimplePointCloudOctomapUpdater::publishLocalOctomap, this ) );
    } else {
      RCLCPP_INFO( logger_,
                   "Local octomap topic '%s' is already published by another updater instance, "
                   "not publishing it again from '%s'.",
                   local_viz_topic_.c_str(), name_space.c_str() );
    }
  }

  // Only create service if explicitly enabled
  if ( publish_service_ ) {
    marker_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>( "distance_ray_marker",
                                                                            rclcpp::QoS( 10 ) );

    // Use a Reentrant callback group to allow parallel execution of service calls
    service_callback_group_ = node_->create_callback_group( rclcpp::CallbackGroupType::Reentrant );
    distance_service_ = node_->create_service<hector_worldmodel_msgs::srv::GetDistanceToObstacle>(
        "get_distance_to_obstacle",
        std::bind( &SimplePointCloudOctomapUpdater::handleGetDistance, this, std::placeholders::_1,
                   std::placeholders::_2 ),
        rclcpp::ServicesQoS(), service_callback_group_ );
  }

  return true;
}

bool SimplePointCloudOctomapUpdater::initialize( const rclcpp::Node::SharedPtr &node )
{
  node_ = node;
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>( node_->get_clock() );
  const auto create_timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
      node->get_node_base_interface(), node->get_node_timers_interface() );
  tf_buffer_->setCreateTimerInterface( create_timer_interface );
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>( *tf_buffer_ );

  /* Enable/disable octomap service */
  enable_octomap_service_ = node_->create_service<std_srvs::srv::SetBool>(
      "enable_octomap", [this]( const std_srvs::srv::SetBool::Request::SharedPtr req,
                                const std_srvs::srv::SetBool::Response::SharedPtr res ) {
        if ( !treeReady() ) {
          res->success = false;
          res->message = "Octomap not ready yet (monitor not attached)";
          return;
        }
        enabled_ = req->data;
        if ( !req->data ) {
          tree_->lockWrite();
          tree_->clear();
          tree_->unlockWrite();
          tree_->triggerUpdateCallback();
          RCLCPP_INFO( logger_, "Octomap disabled and cleared" );
          res->message = "Octomap disabled and cleared";
        } else {
          RCLCPP_INFO( logger_, "Octomap enabled" );
          res->message = "Octomap enabled";
        }
        res->success = true;
      } );

  return true;
}

bool SimplePointCloudOctomapUpdater::treeReady() const
{
  if ( tree_ && monitor_ ) {
    return true;
  }
  RCLCPP_WARN_THROTTLE( logger_, *node_->get_clock(), 5000,
                        "Octomap not ready yet (monitor not attached), ignoring request" );
  return false;
}

void SimplePointCloudOctomapUpdater::publishOctomap()
{
  if ( !treeReady() ) {
    return;
  }
  // Lazy check: Only serialize and publish if there is at least one subscriber
  if ( global_viz_pub_->get_subscription_count() == 0 ) {
    return;
  }

  octomap_msgs::msg::Octomap msg;
  msg.header.frame_id = monitor_->getMapFrame();
  msg.header.stamp = node_->now();

  tree_->lockRead();
  try {
    if ( octomap_msgs::binaryMapToMsg( *tree_, msg ) ) {
      global_viz_pub_->publish( msg );
    }
  } catch ( ... ) {
    RCLCPP_ERROR( logger_, "Error serializing octomap for publishing" );
  }
  tree_->unlockRead();
}

std::vector<OccupiedBox> collectOccupiedLeavesBBX( const octomap::OcTree &tree,
                                                   const octomap::point3d &min,
                                                   const octomap::point3d &max )
{
  std::vector<OccupiedBox> boxes;
  for ( auto it = tree.begin_leafs_bbx( min, max ), end = tree.end_leafs_bbx(); it != end; ++it ) {
    if ( tree.isNodeOccupied( *it ) ) {
      boxes.push_back( { it.getCoordinate(), it.getSize() } );
    }
  }
  return boxes;
}

std::unique_ptr<octomap::OcTree> buildOccupiedTree( const std::vector<OccupiedBox> &boxes,
                                                    double resolution )
{
  auto tree = std::make_unique<octomap::OcTree>( resolution );
  const float occupied_log_odds = tree->getClampingThresMaxLog();
  for ( const OccupiedBox &box : boxes ) {
    if ( box.size <= resolution ) {
      tree->setNodeValue( box.center, occupied_log_odds, /*lazy_eval=*/true );
    } else {
      /* a pruned leaf larger than the output resolution covers several output cells */
      const int steps = static_cast<int>( std::ceil( box.size / resolution ) );
      const double step = box.size / steps;
      const double offset = -box.size / 2.0 + step / 2.0;
      for ( int ix = 0; ix < steps; ++ix ) {
        for ( int iy = 0; iy < steps; ++iy ) {
          for ( int iz = 0; iz < steps; ++iz ) {
            tree->setNodeValue( octomap::point3d( box.center.x() + offset + ix * step,
                                                  box.center.y() + offset + iy * step,
                                                  box.center.z() + offset + iz * step ),
                                occupied_log_odds, /*lazy_eval=*/true );
          }
        }
      }
    }
  }
  tree->updateInnerOccupancy();
  tree->prune();
  return tree;
}

void SimplePointCloudOctomapUpdater::publishLocalOctomap()
{
  if ( !treeReady() ) {
    return;
  }
  // Lazy check: Only extract and publish if there is at least one subscriber
  if ( local_viz_pub_->get_subscription_count() == 0 ) {
    return;
  }

  if ( monitor_->getMapFrame().empty() ) {
    return;
  }

  /* center the crop box on the current robot position in the map frame */
  geometry_msgs::msg::TransformStamped robot_tf;
  try {
    robot_tf = tf_buffer_->lookupTransform( monitor_->getMapFrame(), local_viz_robot_frame_,
                                            tf2::TimePointZero );
  } catch ( tf2::TransformException &ex ) {
    RCLCPP_WARN_THROTTLE(
        logger_, *node_->get_clock(), 5000, "Local octomap: transform '%s' -> '%s' unavailable: %s",
        monitor_->getMapFrame().c_str(), local_viz_robot_frame_.c_str(), ex.what() );
    return;
  }
  const octomap::point3d center( robot_tf.transform.translation.x, robot_tf.transform.translation.y,
                                 robot_tf.transform.translation.z );
  const octomap::point3d extents( local_viz_range_xy_, local_viz_range_xy_, local_viz_range_z_ );

  /* copy the occupied leaves out under the read lock, build and serialize outside of it */
  std::vector<OccupiedBox> boxes;
  tree_->lockRead();
  const double tree_resolution = tree_->getResolution();
  try {
    boxes = collectOccupiedLeavesBBX( *tree_, center - extents, center + extents );
  } catch ( ... ) {
    tree_->unlockRead();
    RCLCPP_ERROR( logger_, "Error extracting local octomap" );
    return;
  }
  tree_->unlockRead();

  const double resolution =
      local_viz_resolution_ > tree_resolution ? local_viz_resolution_ : tree_resolution;
  const auto local_tree = buildOccupiedTree( boxes, resolution );

  octomap_msgs::msg::Octomap msg;
  msg.header.frame_id = monitor_->getMapFrame();
  msg.header.stamp = node_->now();
  if ( octomap_msgs::binaryMapToMsg( *local_tree, msg ) ) {
    local_viz_pub_->publish( msg );
  }
}

void SimplePointCloudOctomapUpdater::start()
{
  if ( point_cloud_subscriber_ )
    return;

  rclcpp::SubscriptionOptions options;
  options.callback_group =
      node_->create_callback_group( rclcpp::CallbackGroupType::MutuallyExclusive );
  /* subscribe to point cloud topic using tf filter*/
  point_cloud_subscriber_ =
      createSensorDataSubscriber<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(
          node_, point_cloud_topic_, options );
  if ( tf_listener_ && tf_buffer_ && !monitor_->getMapFrame().empty() ) {
    received_clouds_ = 0;
    handed_on_clouds_ = 0;
    point_cloud_filter_ = std::make_unique<tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>>(
        *point_cloud_subscriber_, *tf_buffer_, monitor_->getMapFrame(), tf_queue_size_, node_ );
    point_cloud_filter_->registerCallback(
        [this]( const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud ) {
          ++handed_on_clouds_;
          cloudMsgCallback( cloud );
        } );
    // The filter has no failure callback, so its drops are counted here
    point_cloud_subscriber_->registerCallback(
        [this]( const sensor_msgs::msg::PointCloud2::ConstSharedPtr & ) { warnIfCloudsDropped(); } );
    RCLCPP_DEBUG( logger_, "Listening to '%s' using message filter with target frame '%s'",
                  point_cloud_topic_.c_str(), point_cloud_filter_->getTargetFramesString().c_str() );
  } else {
    point_cloud_subscriber_->registerCallback(
        [this]( const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud ) {
          cloudMsgCallback( cloud );
        } );
    RCLCPP_DEBUG( logger_, "Listening to '%s'", point_cloud_topic_.c_str() );
  }
}

void SimplePointCloudOctomapUpdater::stop()
{
  point_cloud_filter_.reset();
  point_cloud_subscriber_.reset();
  global_viz_timer_.reset();
  local_viz_timer_.reset();
  enable_octomap_service_.reset();
  distance_service_.reset();
}

void SimplePointCloudOctomapUpdater::warnIfCloudsDropped()
{
  // More clouds than the filter queue holds are not handed on, so it dropped the oldest
  if ( ++received_clouds_ - handed_on_clouds_ <= tf_queue_size_ )
    return;
  // Only further drops warn again
  received_clouds_ = handed_on_clouds_ + tf_queue_size_;
  RCLCPP_WARN_THROTTLE(
      logger_, *node_->get_clock(), 5000,
      "Dropping clouds of '%s', their transform to '%s' is more than %d clouds late",
      point_cloud_topic_.c_str(), monitor_->getMapFrame().c_str(), tf_queue_size_ );
}

void SimplePointCloudOctomapUpdater::cloudMsgCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg )
{
  RCLCPP_DEBUG( logger_, "Received a new point cloud message" );
  // The tf message filter also calls back from the tf listener thread
  const std::lock_guard<std::mutex> lock( cloud_mutex_ );

  if ( !enabled_ || !treeReady() ) {
    return;
  }

  rclcpp::Time start = rclcpp::Clock( RCL_ROS_TIME ).now();

  if ( max_update_rate_ > 0 ) {
    // ensure we are not updating the octomap representation too often
    if ( ( node_->now() - last_update_time_ ) <=
         rclcpp::Duration::from_seconds( 1.0 / max_update_rate_ ) )
      return;
    last_update_time_ = node_->now();
  }

  if ( monitor_->getMapFrame().empty() )
    monitor_->setMapFrame( cloud_msg->header.frame_id );

  /* get transform for cloud into map frame */
  tf2::Stamped<tf2::Transform> map_h_sensor;
  if ( monitor_->getMapFrame() == cloud_msg->header.frame_id ) {
    map_h_sensor.setIdentity();
  } else {
    if ( tf_buffer_ ) {
      try {
        tf2::fromMsg( tf_buffer_->lookupTransform(
                          monitor_->getMapFrame(), cloud_msg->header.frame_id,
                          cloud_msg->header.stamp, rclcpp::Duration::from_seconds( tf_timeout_ ) ),
                      map_h_sensor );
      } catch ( tf2::TransformException &ex ) {
        RCLCPP_ERROR_STREAM_THROTTLE( logger_, *node_->get_clock(), 5000,
                                      "Transform error of sensor data: " << ex.what()
                                                                         << "; quitting callback" );
        return;
      }
    } else
      return;
  }

  /* compute sensor origin in map frame */
  const tf2::Vector3 &sensor_origin_tf = map_h_sensor.getOrigin();
  octomap::point3d sensor_origin( sensor_origin_tf.getX(), sensor_origin_tf.getY(),
                                  sensor_origin_tf.getZ() );

  // Check if sensor origin is within octree coordinate bounds
  octomap::OcTreeKey dummy_key;
  if ( !tree_->coordToKeyChecked( sensor_origin, dummy_key ) ) {
    RCLCPP_WARN_THROTTLE(
        logger_, *node_->get_clock(), 5000,
        "Sensor origin (%.2f, %.2f, %.2f) is outside octree bounds, skipping update",
        sensor_origin.x(), sensor_origin.y(), sensor_origin.z() );
    return;
  }

  if ( !updateTransformCache( cloud_msg->header.frame_id, cloud_msg->header.stamp ) )
    return;

  cells_.clear();
  tree_->lockRead();

  try {
    /* find which cells this point cloud indicates should be occupied, and trace the rays to
     * them to find which it indicates should be free */
    for ( unsigned int row = 0; row < cloud_msg->height; row += point_subsample_ ) {
      // Re-derive the iterator from the row start so that a width that is not a multiple of
      // point_subsample_ does not carry an offset over into the next row.
      sensor_msgs::PointCloud2ConstIterator<float> pt_iter( *cloud_msg, "x" );
      pt_iter += static_cast<int>( row * cloud_msg->width );
      for ( unsigned int col = 0; col < cloud_msg->width;
            col += point_subsample_, pt_iter += point_subsample_ ) {
        /* check for NaN */
        if ( !std::isnan( pt_iter[0] ) && !std::isnan( pt_iter[1] ) && !std::isnan( pt_iter[2] ) ) {

          const auto pt = tf2::Vector3( pt_iter[0], pt_iter[1], pt_iter[2] );
          const auto length2 = pt.length2();
          if ( length2 < min_range_sq_ ) {
            continue;
          }
          tf2::Vector3 point_tf = map_h_sensor * pt;

          if ( length2 > max_range_sq_ ) {
            tf2::Vector3 clipped_point_tf =
                map_h_sensor *
                ( tf2::Vector3( pt_iter[0], pt_iter[1], pt_iter[2] ).normalize() * max_range_ );
            cells_.addClipped( tree_->coordToKey( clipped_point_tf.getX(), clipped_point_tf.getY(),
                                                  clipped_point_tf.getZ() ) );
          } else {
            cells_.addOccupied(
                tree_->coordToKey( point_tf.getX(), point_tf.getY(), point_tf.getZ() ) );
          }
        }
      }
    }
    cells_.traceRays( *tree_, sensor_origin );
  } catch ( ... ) {
    tree_->unlockRead();
    return;
  }

  tree_->unlockRead();

  tree_->lockWrite();

  try {
    cells_.updateTree( *tree_ );
  } catch ( ... ) {
    RCLCPP_ERROR( logger_, "Internal error while updating octree" );
  }
  tree_->unlockWrite();
  RCLCPP_DEBUG( logger_, "Processed point cloud in %lf ms",
                ( node_->now() - start ).seconds() * 1000.0 );
  tree_->triggerUpdateCallback();
}

void SimplePointCloudOctomapUpdater::handleGetDistance(
    const hector_worldmodel_msgs::srv::GetDistanceToObstacle::Request::SharedPtr req,
    const hector_worldmodel_msgs::srv::GetDistanceToObstacle::Response::SharedPtr res )
{
  // Default response: no obstacle found
  res->distance = -1.0;
  res->end_point.header.stamp = node_->now();
  res->end_point.point.x = std::numeric_limits<double>::quiet_NaN();
  res->end_point.point.y = std::numeric_limits<double>::quiet_NaN();
  res->end_point.point.z = std::numeric_limits<double>::quiet_NaN();

  if ( !treeReady() ) {
    return;
  }
  res->end_point.header.frame_id = monitor_->getMapFrame();

  // get position of point stamped header frame in map frame
  tf2::Stamped<tf2::Transform> map_h_sensor;
  if ( monitor_->getMapFrame() == req->point.header.frame_id ) {
    map_h_sensor.setIdentity();
  } else {
    if ( tf_buffer_ ) {
      try {
        tf2::fromMsg( tf_buffer_->lookupTransform(
                          monitor_->getMapFrame(), req->point.header.frame_id,
                          req->point.header.stamp, rclcpp::Duration::from_seconds( tf_timeout_ ) ),
                      map_h_sensor );
      } catch ( tf2::TransformException &ex ) {
        RCLCPP_ERROR_STREAM_THROTTLE( logger_, *node_->get_clock(), 5000,
                                      "Transform error of sensor data: " << ex.what()
                                                                         << "; quitting callback" );
        return;
      }
    } else
      return;
  }
  // transform given direction in point msg to octomap frame
  tf2::Vector3 direction_tf =
      map_h_sensor.getBasis() *
      tf2::Vector3( req->point.point.x, req->point.point.y, req->point.point.z );
  // cast ray from sensor origin in the given direction
  octomap::point3d sensor_origin( map_h_sensor.getOrigin().getX(), map_h_sensor.getOrigin().getY(),
                                  map_h_sensor.getOrigin().getZ() );
  octomap::point3d direction( direction_tf.getX(), direction_tf.getY(), direction_tf.getZ() );
  octomap::point3d end_ray;
  tree_->lockRead();
  bool hit = tree_->castRay( sensor_origin, direction, end_ray, true );
  tree_->unlockRead();

  // compute distance to end ray and fill response - if no hit, distance is infinity
  res->distance = hit ? ( sensor_origin - end_ray ).norm() : std::numeric_limits<double>::infinity();
  res->end_point.header.frame_id = monitor_->getMapFrame();
  res->end_point.header.stamp = node_->now();
  // if not hit, end point is NaN (already set above)
  if ( hit ) {
    res->end_point.point.x = end_ray.x();
    res->end_point.point.y = end_ray.y();
    res->end_point.point.z = end_ray.z();
  }

  // Publish marker
  geometry_msgs::msg::Point start_point;
  start_point.x = map_h_sensor.getOrigin().getX();
  start_point.y = map_h_sensor.getOrigin().getY();
  start_point.z = map_h_sensor.getOrigin().getZ();
  publishMarker( start_point, res->end_point.point, direction_tf );
}

void SimplePointCloudOctomapUpdater::publishMarker( const geometry_msgs::msg::Point &start,
                                                    const geometry_msgs::msg::Point &end,
                                                    const tf2::Vector3 &direction ) const
{
  visualization_msgs::msg::Marker m;
  m.header.frame_id = monitor_->getMapFrame();
  m.header.stamp = node_->now();
  m.ns = "get_distance_to_obstacle";
  m.id = 0;
  m.type = visualization_msgs::msg::Marker::LINE_STRIP;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.scale.x = 0.02;
  m.color.r = 1.0f;
  m.color.g = 0.0f;
  m.color.b = 0.0f;
  m.color.a = 1.0f;
  m.points.push_back( start );

  // If the ray was not hit, we draw a line in the direction of the ray with length 1.0
  if ( std::isnan( end.x ) || std::isnan( end.y ) || std::isnan( end.z ) ) {
    geometry_msgs::msg::Point end_point;
    end_point.x = start.x + direction.getX();
    end_point.y = start.y + direction.getY();
    end_point.z = start.z + direction.getZ();
    m.points.push_back( end_point );

    m.color.r = 0.0f;
    m.color.g = 0.0f;
    m.color.b = 1.0f;
  } else
    m.points.push_back( end );

  marker_pub_->publish( m );
}

ShapeHandle SimplePointCloudOctomapUpdater::excludeShape( const shapes::ShapeConstPtr &shape )
{
  (void)shape;
  return ShapeHandle();
}

void SimplePointCloudOctomapUpdater::forgetShape( ShapeHandle handle ) { (void)handle; }

} // namespace occupancy_map_monitor
