/*
 * Copyright (c) 2012, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef WAYPOINT_SELECTOR_TOOL_H
#define WAYPOINT_SELECTOR_TOOL_H

#include <mutex>

#include <ros/ros.h>
#include <rviz/tool.h>

#include <std_msgs/Empty.h>
#include <rviz_plugin_waypoint_selector/Waypoint.h>
#include <rviz_plugin_waypoint_selector/Waypoints.h>

namespace Ogre
{
class SceneNode;
class Vector3;
}

namespace rviz
{
class VectorProperty;
class VisualizationManager;
class ViewportMouseEvent;
}

namespace rviz_plugin_waypoint_selector
{
  
// Here we declare our new subclass of rviz::Tool.  Every tool
// which can be added to the tool bar is a subclass of
// rviz::Tool.
class WaypointSelectorTool: public rviz::Tool
{
Q_OBJECT
public:
  WaypointSelectorTool();
  ~WaypointSelectorTool();

  virtual void onInitialize();

  virtual void activate();
  virtual void deactivate();

  virtual int processMouseEvent( rviz::ViewportMouseEvent& event );

  virtual void load( const rviz::Config& config );
  virtual void save( rviz::Config config ) const;

private:

  ros::NodeHandle nh_;

  ros::Publisher waypoints_pub_;
  ros::Subscriber set_waypoints_sub_;
  ros::Subscriber clear_waypoints_sub_;

  bool is2D_;
  std::mutex waypoint_mutex_;
  std::string waypoint_resource_;
  Ogre::SceneNode* moving_waypoint_node_;
  rviz::VectorProperty* moving_waypoint_property_;
  
  std::vector<Ogre::SceneNode*> waypoint_nodes_;


  void setWaypointsCallback(const rviz_plugin_waypoint_selector::Waypoints &msg);
  void clearWaypointsCallback(const std_msgs::Empty &msg);

  void makeWaypointSceneNode( const Ogre::Vector3& position );
  void publishWaypoints();
  void deleteWaypoints();
};

} // end namespace rviz_plugin_waypoint_selector

#endif // WAYPOINT_SELECTOR_TOOL_H
