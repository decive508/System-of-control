#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>
namespace {

struct Waypoint {
    std::string name;
    double x;
    double y;
    double z;
};
const double TAKEOFF_ALT = 1.0;     
const double ARRIVAL_RADIUS = 0.5;  
const double HOLD_TIME = 1.0;       
const double LOG_PERIOD = 0.1;     
const double LOOP_RATE = 20.0;      
const char* LOG_FILE = "flight_log.csv";
const Waypoint POINT_B = {"B", 30.0, 20.0, 10.0};
const Waypoint POINT_C = {"C", 60.0, 5.0, 15.0};
const Waypoint POINT_D = {"D", 60.0, -5.0, 10.0};
mavros_msgs::State g_state;
geometry_msgs::PoseStamped g_pose;
bool g_pose_ready = false;
double g_path_len = 0.0;
bool g_count_path = false;

void stateCb(const mavros_msgs::State::ConstPtr& msg) {
    g_state = *msg;
}

void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    if (g_pose_ready && g_count_path) {
        const double dx = msg->pose.position.x - g_pose.pose.position.x;
        const double dy = msg->pose.position.y - g_pose.pose.position.y;
        const double dz = msg->pose.position.z - g_pose.pose.position.z;
        g_path_len += std::sqrt(dx * dx + dy * dy + dz * dz);
    }
    g_pose = *msg;
    g_pose_ready = true;
}

double distanceTo(const Waypoint& w) {
    const double dx = w.x - g_pose.pose.position.x;
    const double dy = w.y - g_pose.pose.position.y;
    const double dz = w.z - g_pose.pose.position.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

geometry_msgs::PoseStamped makeSetpoint(const Waypoint& w) {
    geometry_msgs::PoseStamped sp;
    sp.header.stamp = ros::Time::now();
    sp.header.frame_id = "map";
    sp.pose.position.x = w.x;
    sp.pose.position.y = w.y;
    sp.pose.position.z = w.z;
    sp.pose.orientation.w = 1.0;
    return sp;
}
class ArrivalCheck {
public:
    void reset() { inside_ = false; }
    bool update(double dist) {
        const ros::Time now = ros::Time::now();
        if (dist >= ARRIVAL_RADIUS) {
            inside_ = false;
            return false;
        }
        if (!inside_) {
            inside_ = true;
            since_ = now;
        }
        return (now - since_).toSec() >= HOLD_TIME;
    }

private:
    bool inside_ = false;
    ros::Time since_;
};

}  

int main(int argc, char** argv) {
    ros::init(argc, argv, "drone_ctrl_ardupilot");
    ros::NodeHandle nh;

    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state", 10, stateCb);
    ros::Subscriber pose_sub =
        nh.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 20, poseCb);
    ros::Publisher sp_pub =
        nh.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    ros::ServiceClient takeoff_client = nh.serviceClient<mavros_msgs::CommandTOL>("/mavros/cmd/takeoff");
    ros::ServiceClient mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");

    ros::Rate rate(LOOP_RATE);
    ROS_INFO("Waiting for the connection to ArduCopter (MAVROS) ...");
    while (ros::ok() && (!g_state.connected || !g_pose_ready)) {
        ros::spinOnce();
        rate.sleep();
    }
    if (!ros::ok()) return 0;
    const Waypoint point_a = {"A", g_pose.pose.position.x, g_pose.pose.position.y, TAKEOFF_ALT};
    const Waypoint point_home = {"A (return)", point_a.x, point_a.y, point_a.z};
    std::vector<Waypoint> route;
    route.push_back(point_a);
    route.push_back(POINT_B);
    route.push_back(POINT_C);
    route.push_back(POINT_D);
    route.push_back(point_home);

    for (std::size_t i = 0; i < route.size(); ++i) {
        ROS_INFO("Route point %zu  %-10s (%.2f, %.2f, %.2f)", i, route[i].name.c_str(),
                 route[i].x, route[i].y, route[i].z);
    }

    std::ofstream log(LOG_FILE);
    if (!log.is_open()) {
        ROS_ERROR("Cannot open log file '%s' for writing.", LOG_FILE);
        return 1;
    }
    log << std::fixed << std::setprecision(3);
    log << "Time,X,Y,Z,Target_Index,Distance_to_Target\n";

    mavros_msgs::SetMode guided_cmd;
    guided_cmd.request.custom_mode = "GUIDED";
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    mavros_msgs::CommandTOL takeoff_cmd;
    takeoff_cmd.request.altitude = TAKEOFF_ALT;
    takeoff_cmd.request.min_pitch = 0.0;
    takeoff_cmd.request.yaw = 0.0;
    takeoff_cmd.request.latitude = 0.0;
    takeoff_cmd.request.longitude = 0.0;

    enum Phase { PREPARE, TAKEOFF, FLIGHT } phase = PREPARE;
    bool takeoff_sent = false;
    std::size_t idx = 0;  
    ArrivalCheck arrival;
    ros::Time last_request = ros::Time(0);
    ros::Time mission_start, leg_start, last_log;
    std::vector<double> leg_times;
    while (ros::ok()) {
        ros::spinOnce();
        const ros::Time now = ros::Time::now();

        if (phase == PREPARE) {
            if ((now - last_request).toSec() > 3.0) {
                last_request = now;
                if (g_state.mode != "GUIDED") {
                    if (mode_client.call(guided_cmd) && guided_cmd.response.mode_sent) {
                        ROS_INFO("GUIDED mode requested");
                    }
                } else if (!g_state.armed) {
                    if (arming_client.call(arm_cmd) && arm_cmd.response.success) {
                        ROS_INFO("Vehicle armed");
                    } else {
                        ROS_WARN("Arming refused (pre-arm checks?). Retrying ...");
                    }
                } else if (!takeoff_sent) {
                    if (takeoff_client.call(takeoff_cmd) && takeoff_cmd.response.success) {
                        ROS_INFO("Take-off to %.1f m", TAKEOFF_ALT);
                        takeoff_sent = true;
                        phase = TAKEOFF;
                        arrival.reset();
                    } else {
                        ROS_WARN("Take-off command refused. Retrying ...");
                    }
                }
            }
        } else if (phase == TAKEOFF) {
            const double dz = std::fabs(TAKEOFF_ALT - g_pose.pose.position.z);
            ROS_INFO_THROTTLE(1.0, "Taking off: %.2f m to the target altitude", dz);
            if (arrival.update(dz)) {
                ROS_INFO("Take-off complete, mission starts");
                phase = FLIGHT;
                idx = 1;
                arrival.reset();
                g_path_len = 0.0;
                g_count_path = true;
                mission_start = leg_start = last_log = now;
                sp_pub.publish(makeSetpoint(route[idx]));
                ROS_INFO("Flying to %s (%.2f, %.2f, %.2f)", route[idx].name.c_str(),
                         route[idx].x, route[idx].y, route[idx].z);
            }
        } else {
            const Waypoint& goal = route[idx];
            sp_pub.publish(makeSetpoint(goal));
            const double dist = distanceTo(goal);

            if ((now - last_log).toSec() >= LOG_PERIOD - 1e-6) {
                log << (now - mission_start).toSec() << "," << g_pose.pose.position.x << ","
                    << g_pose.pose.position.y << "," << g_pose.pose.position.z << "," << idx << ","
                    << dist << "\n";
                last_log = now;
            }
            ROS_INFO_THROTTLE(1.0, "-> %s: %.2f m left", goal.name.c_str(), dist);

            if (arrival.update(dist)) {
                leg_times.push_back((now - leg_start).toSec());
                ROS_INFO("%s reached (leg time %.2f s)", goal.name.c_str(), leg_times.back());
                ++idx;
                leg_start = now;
                arrival.reset();
                if (idx >= route.size()) break;
                ROS_INFO("Flying to %s (%.2f, %.2f, %.2f)", route[idx].name.c_str(), route[idx].x,
                         route[idx].y, route[idx].z);
            }
        }

        rate.sleep();
    }

    log.close();
    g_count_path = false;
    const bool complete = (phase == FLIGHT && idx >= route.size());
    if (phase == FLIGHT) {
        const double total = (ros::Time::now() - mission_start).toSec();
        if (complete) {
            ROS_INFO("=== MISSION COMPLETE ===");
        } else {
            ROS_WARN("=== MISSION INTERRUPTED (%zu of %zu legs flown) ===", leg_times.size(),
                     route.size() - 1);
        }
        ROS_INFO("Total time:  %.2f s", total);
        ROS_INFO("Path length: %.2f m", g_path_len);
        for (std::size_t i = 0; i < leg_times.size(); ++i) {
            ROS_INFO("Leg %s -> %s: %.2f s", route[i].name.c_str(), route[i + 1].name.c_str(),
                     leg_times[i]);
        }
    }
    if (complete && ros::ok()) {
        mavros_msgs::SetMode land_cmd;
        land_cmd.request.custom_mode = "LAND";
        if (mode_client.call(land_cmd) && land_cmd.response.mode_sent) {
            ROS_INFO("Landing (LAND mode)");
        } else {
            ROS_WARN("Could not switch to LAND, land the vehicle manually.");
        }
    }

    return 0;
}
