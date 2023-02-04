/*
 * Copyright (c) 2011, Willow Garage, Inc.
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

#include <OGRE/OgreSceneNode.h>
#include <OGRE/OgreSceneManager.h>
#include <OGRE/OgreEntity.h>

#include <ros/console.h>

#include <rviz/viewport_mouse_event.h>
#include <rviz/visualization_manager.h>
#include <rviz/mesh_loader.h>
#include <rviz/geometry.h>
#include <rviz/properties/vector_property.h>

#include "waypoint_selector_tool.h"

namespace rviz_plugin_waypoint_selector
{
  
// Construction and destruction
// ^^^^^^^^^^^^^^^^^^^^^^^^^^^^
//
// The constructor must have no arguments, so we can't give the
// constructor the parameters it needs to fully initialize.
//
// Here we set the "shortcut_key_" member variable defined in the
// superclass to declare which key will activate the tool.
WaypointSelectorTool::WaypointSelectorTool()
  : moving_waypoint_node_( NULL )
  , moving_waypoint_property_( NULL )
{
  shortcut_key_ = 'w';
  is2D_ = true;
  waypoints_pub_ = nh_.advertise<rviz_plugin_waypoint_selector::Waypoints>("/rviz_plugin_waypoint_selector/rviz_waypoints", 1, true);
  set_waypoints_sub_ = nh_.subscribe("/rviz_plugin_waypoint_selector/set_waypoints", 1, &WaypointSelectorTool::setWaypointsCallback, this);
  clear_waypoints_sub_ = nh_.subscribe("/rviz_plugin_waypoint_selector/clear_waypoints", 1, &WaypointSelectorTool::clearWaypointsCallback, this);
}

// The destructor destroys the Ogre scene nodes for the waypoints so they
// disappear from the 3D scene.  The destructor for a Tool subclass is
// only called when the tool is removed from the toolbar with the "-"
// button.
WaypointSelectorTool::~WaypointSelectorTool()
{
  waypoint_mutex_.lock();
  for( unsigned i = 0; i < waypoint_nodes_.size(); i++ )
  {
    scene_manager_->destroySceneNode( waypoint_nodes_[ i ]);
  }
  waypoint_mutex_.unlock();
}

// onInitialize() is called by the superclass after scene_manager_ and
// context_ are set.  It should be called only once per instantiation.
// This is where most one-time initialization work should be done.
// onInitialize() is called during initial instantiation of the tool
// object.  At this point the tool has not been activated yet, so any
// scene objects created should be invisible or disconnected from the
// scene at this point.
//
// In this case we load a mesh object with the shape and appearance of
// the waypoint, create an Ogre::SceneNode for the moving waypoint, and then
// set it invisible.
void WaypointSelectorTool::onInitialize()
{
  waypoint_mutex_.lock();
  //waypoint_resource_ = "package://rviz_plugin_waypoint_selector/media/flag.dae";
  waypoint_resource_ = "package://rviz_plugin_waypoint_selector/media/flag3.dae";

  if( rviz::loadMeshFromResource( waypoint_resource_ ).isNull() )
  {
    ROS_ERROR( "WaypointSelectorTool: failed to load model resource '%s'.", waypoint_resource_.c_str() );
    return;
  }

  moving_waypoint_node_ = scene_manager_->getRootSceneNode()->createChildSceneNode();
  Ogre::Entity* entity = scene_manager_->createEntity( waypoint_resource_ );
  moving_waypoint_node_->attachObject( entity );
  moving_waypoint_node_->setVisible( false );
  waypoint_mutex_.unlock();
}


// ROS Methods
// ^^^^^^^^^^^^^^^^^^^^^^^^^^^^
void WaypointSelectorTool::setWaypointsCallback(const rviz_plugin_waypoint_selector::Waypoints &msg)
{
  waypoint_mutex_.lock();
  rviz::Property* container = getPropertyContainer();

  // if moving waypoint is active, remove its property from the list
  // before deleting the current waypoints so that we don't seg fault
  if (moving_waypoint_property_)
  {
    container->takeChild(moving_waypoint_property_);
  }

  // remove all current waypoints
  deleteWaypoints();

  // add new waypoints
  for (auto iter = msg.waypoints.begin(); iter != msg.waypoints.end(); iter++)
  {
    Ogre::Vector3 pos;
    pos.x = iter->position.x;
    pos.y = iter->position.y;
    pos.z = is2D_ ? 0.0 : iter->position.z;

    // drop waypoint at position
    makeWaypointSceneNode( pos );

    // add waypoint to container list
    rviz::VectorProperty *property = new rviz::VectorProperty( QString::fromStdString(iter->id) );
    property->setVector( pos );
    property->setReadOnly( true );
    container->addChild( property );
  }

  // restore the moving waypoint to the end of the list
  if (moving_waypoint_property_)
  {
    container->addChild(moving_waypoint_property_);
  }

  waypoint_mutex_.unlock();
}


void WaypointSelectorTool::clearWaypointsCallback(const std_msgs::Empty &msg)
{
  waypoint_mutex_.lock();
  rviz::Property* container = getPropertyContainer();

  // if moving waypoint is active, remove its property from the list
  // before deleting the current waypoints so that we don't seg fault
  if (moving_waypoint_property_)
  {
    container->takeChild(moving_waypoint_property_);
  }

  // delete all waypoints
  deleteWaypoints();

  // restore the moving waypoint property to the end of the list
  if (moving_waypoint_property_)
  {
    container->addChild(moving_waypoint_property_);
  }

  waypoint_mutex_.unlock();
}


// Activation and deactivation
// ^^^^^^^^^^^^^^^^^^^^^^^^^^^
//
// activate() is called when the tool is started by the user, either
// by clicking on its button in the toolbar or by pressing its hotkey.
//
// First we set the moving waypoint node to be visible, then we create an
// rviz::VectorProperty to show the user the position of the waypoint.
// Unlike rviz::Display, rviz::Tool is not a subclass of
// rviz::Property, so when we want to add a tool property we need to
// get the parent container with getPropertyContainer() and add it to
// that.
//
// We wouldn't have to set moving_waypoint_property_ to be read-only, but
// if it were writable the waypoint should really change position when the
// user edits the property.  This is a fine idea, and is possible, but
// is left as an exercise for the reader.
void WaypointSelectorTool::activate()
{
  waypoint_mutex_.lock();
  if( moving_waypoint_node_ )
  {
    moving_waypoint_node_->setVisible( true );

    moving_waypoint_property_ = new rviz::VectorProperty( "waypoint_" + QString::number(waypoint_nodes_.size()+1));
    moving_waypoint_property_->setReadOnly( true );
    getPropertyContainer()->addChild( moving_waypoint_property_ );
  }
  waypoint_mutex_.unlock();
}

// deactivate() is called when the tool is being turned off because
// another tool has been chosen.
//
// We make the moving waypoint invisible, then delete the current waypoint
// property.  Deleting a property also removes it from its parent
// property, so that doesn't need to be done in a separate step.  If
// we didn't delete it here, it would stay in the list of waypoints when
// we switch to another tool.
//
// We also publish the list of new waypoints and delete them from the waypoint list
void WaypointSelectorTool::deactivate()
{
  waypoint_mutex_.lock();
  if( moving_waypoint_node_ )
  {
    moving_waypoint_node_->setVisible( false );
    delete moving_waypoint_property_;
    moving_waypoint_property_ = NULL;
  }
  waypoint_mutex_.unlock();
}


// Handling mouse events
// ^^^^^^^^^^^^^^^^^^^^^
//
// processMouseEvent() is sort of the main function of a Tool, because
// mouse interactions are the point of Tools.
//
// We use the utility function rviz::getPointOnPlaneFromWindowXY() to
// see where on the ground plane the user's mouse is pointing, then
// move the moving waypoint to that point and update the VectorProperty.
//
// If this mouse event was a left button press, we want to save the
// current waypoint location.  Therefore we make a new waypoint at the same
// place.
int WaypointSelectorTool::processMouseEvent( rviz::ViewportMouseEvent& event )
{
  if( !moving_waypoint_node_ )
  {
    return Render;
  }

  waypoint_mutex_.lock();
  
  Ogre::Vector3 intersection;
  Ogre::Plane ground_plane( Ogre::Vector3::UNIT_Z, 0.0f );
  if( rviz::getPointOnPlaneFromWindowXY( event.viewport,
                                         ground_plane,
                                         event.x, event.y, intersection ))
  {
    moving_waypoint_node_->setVisible( true );
    moving_waypoint_node_->setPosition( intersection );
    moving_waypoint_property_->setVector( intersection );

    if( event.leftDown() )
    {
      // drop a new waypoint at the moving waypoint position
      makeWaypointSceneNode( intersection );

      // build a new property for the moving waypoint
      moving_waypoint_property_ = new rviz::VectorProperty( "waypoint_" + QString::number( waypoint_nodes_.size()+1 ));
      moving_waypoint_property_->setReadOnly( true );
      getPropertyContainer()->addChild( moving_waypoint_property_ );

      // publish new waypoint list
      publishWaypoints();
    }
  }
  else
  {
    moving_waypoint_node_->setVisible( false ); // If the mouse is not pointing at the ground plane, don't show the waypoint.
  }

  waypoint_mutex_.unlock();
  return Render;
}


// Helper Methods
// ^^^^^^^^^^^^^^^^^^^^^^^^^^^^

void WaypointSelectorTool::publishWaypoints()
{
  rviz::Property* container = getPropertyContainer();
  rviz_plugin_waypoint_selector::Waypoints waypoints_msg;
  rviz_plugin_waypoint_selector::Waypoint waypoint;
  geometry_msgs::Point point;

  for( int i = 0; i < container->numChildren(); i++ )
  {
    // do not publish the moving waypoint
    rviz::VectorProperty* position_prop = dynamic_cast<rviz::VectorProperty*>(container->childAt( i ));
    if (!position_prop || position_prop == moving_waypoint_property_)
      continue;
    
    // transfer waypoint to ros message
    Ogre::Vector3 vector = position_prop->getVector();
    point.x = vector.x;
    point.y = vector.y;
    point.z = vector.z;

    waypoint.position = point;
    waypoint.id = position_prop->getName().toStdString();

    waypoints_msg.waypoints.push_back(waypoint);
  }

  waypoints_pub_.publish(waypoints_msg);
}


void WaypointSelectorTool::deleteWaypoints()
{
  rviz::Property* container = getPropertyContainer();

  // clear waypoint properties
  for( int i = 0; i < container->numChildren(); )
  {
    // transfer point to ros message type
    rviz::VectorProperty* property = dynamic_cast<rviz::VectorProperty*>(container->childAt( i ));
    if (!property)
      i++;

    // don't increment index if deleting a child
    // since next child will become the current index
    delete container->takeChild(property);
  }

  // clear waypoint scene nodes
  for( unsigned i = 0; i < waypoint_nodes_.size(); i++ )
  {
    scene_manager_->destroySceneNode( waypoint_nodes_[ i ]);
  }
  waypoint_nodes_.clear();
}


// Create a new waypoint in the Ogre scene and save its scene node in a list.
void WaypointSelectorTool::makeWaypointSceneNode( const Ogre::Vector3& position )
{
  // create waypoint scene node
  Ogre::SceneNode* node = scene_manager_->getRootSceneNode()->createChildSceneNode();
  Ogre::Entity* entity = scene_manager_->createEntity( waypoint_resource_ );
  node->attachObject( entity );
  node->setVisible( true );
  node->setPosition( position );
  waypoint_nodes_.push_back( node );
}


// Loading and saving the waypoints
// ^^^^^^^^^^^^^^^^^^^^^^^^^^^^
//
// Tools with a fixed set of Property objects representing adjustable
// parameters are typically just created in the tool's constructor and
// added to the Property container (getPropertyContainer()).  In that
// case, the Tool subclass does not need to override load() and save()
// because the default behavior is to read all the Properties in the
// container from the Config object.
//
// Here however, we have a list of named waypoint positions of unknown
// length, so we need to implement save() and load() ourselves.
//
// We first save the class ID to the config object so the
// rviz::ToolManager will know what to instantiate when the config
// file is read back in.
void WaypointSelectorTool::save( rviz::Config config ) const
{
  config.mapSetValue( "Class", getClassId() );

  // The top level of this tool's Config is a map, but our waypoints
  // should go in a list, since they may or may not have unique keys.
  // Therefore we make a child of the map (``waypoints_config``) to store
  // the list.
  rviz::Config waypoints_config = config.mapMakeChild( "Waypoints" );

  // To read the positions and names of the waypoints, we loop over the
  // the children of our Property container:
  rviz::Property* container = getPropertyContainer();
  int num_children = container->numChildren();
  for( int i = 0; i < num_children; i++ )
  {
    rviz::Property* position_prop = container->childAt( i );
    // For each Property, we create a new Config object representing a
    // single waypoint and append it to the Config list.
    rviz::Config waypoint_config = waypoints_config.listAppendNew();
    // Into the waypoint's config we store its name:
    waypoint_config.mapSetValue( "Name", position_prop->getName() );
    // ... and its position.
    position_prop->save( waypoint_config );
  }
}

// In a tool's load() function, we don't need to read its class
// because that has already been read and used to instantiate the
// object before this can have been called.
void WaypointSelectorTool::load( const rviz::Config& config )
{
  // Here we get the "Waypoints" sub-config from the tool config and loop over its entries:
  rviz::Config waypoints_config = config.mapGetChild( "Waypoints" );
  int num_waypoints = waypoints_config.listLength();
  for( int i = 0; i < num_waypoints; i++ )
  {
    rviz::Config waypoint_config = waypoints_config.listChildAt( i );
    // At this point each ``waypoint_config`` represents a single waypoint.
    //
    // Here we provide a default name in case the name is not in the config file for some reason:
    QString name = "Waypoint " + QString::number( i + 1 );
    // Then we use the convenience function mapGetString() to read the
    // name from ``waypoint_config`` if it is there.  (If no "Name" entry
    // were present it would return false, but we don't care about
    // that because we have already set a default.)
    waypoint_config.mapGetString( "Name", &name );
    // Given the name we can create an rviz::VectorProperty to display the position:
    rviz::VectorProperty* prop = new rviz::VectorProperty( name );
    // Then we just tell the property to read its contents from the config, and we've read all the data.
    prop->load( waypoint_config );
    // We finish each waypoint by marking it read-only (as discussed
    // above), adding it to the property container, and finally making
    // an actual visible waypoint object in the 3D scene at the correct
    // position.
    prop->setReadOnly( true );
    getPropertyContainer()->addChild( prop );
    makeWaypointSceneNode( prop->getVector() );
  }
}

// End of .cpp file
// ^^^^^^^^^^^^^^^^
//
// At the end of every plugin class implementation, we end the
// namespace and then tell pluginlib about the class.  It is important
// to do this in global scope, outside our package's namespace.

} // end namespace rviz_plugin_waypoint_selector

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(rviz_plugin_waypoint_selector::WaypointSelectorTool, rviz::Tool)
