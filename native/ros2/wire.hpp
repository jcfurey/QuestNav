// CDR layout shared by the Fast DDS and native Zenoh endpoints.
#pragma once
#include "Odometry.h"
#include <fastcdr/Cdr.h>

inline void write_pose(eprosima::fastcdr::Cdr &cdr, const geometry_msgs_msg_dds__Pose_ &pose)
{
    const auto &p = pose.position;
    const auto &q = pose.orientation;
    cdr << p.x << p.y << p.z << q.x << q.y << q.z << q.w;
}

inline void write_pose_stamped(eprosima::fastcdr::Cdr &cdr,
                               const geometry_msgs_msg_dds__PoseStamped_ &m)
{
    cdr << m.header.stamp.sec << m.header.stamp.nanosec << m.header.frame_id;
    write_pose(cdr, m.pose);
}

inline void write_odometry(eprosima::fastcdr::Cdr &cdr, const nav_msgs_msg_dds__Odometry_ &m)
{
    cdr << m.header.stamp.sec << m.header.stamp.nanosec << m.header.frame_id << m.child_frame_id;
    write_pose(cdr, m.pose.pose);
    cdr.serialize_array(m.pose.covariance, 36);
    const auto &v = m.twist.twist.linear;
    const auto &w = m.twist.twist.angular;
    cdr << v.x << v.y << v.z << w.x << w.y << w.z;
    cdr.serialize_array(m.twist.covariance, 36);
}
