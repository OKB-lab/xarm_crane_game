#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <control_msgs/msg/joint_jog.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_msgs/msg/float64.hpp>
// #include <hand_control_interfaces/msg/move_hand.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#define al_1    0
#define al_2    -M_PI / 2
#define al_3    0
#define al_4    -M_PI / 2
#define al_5     M_PI / 2
#define al_6    -M_PI / 2

#define off_1   0
#define off_2   -1.3849179
#define off_3    1.3849179
#define off_4   0.0
#define off_5   0.0
#define off_6   -M_PI / 4

using namespace std::chrono_literals;

class JoystickCraneNode : public rclcpp::Node{
    public:
        JoystickCraneNode() : Node("joy_to_servo_node") {
            twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
                "/servo_server/delta_twist_cmds", 10
            );
            
            // hand_pub_ = this->create_publisher<hand_control_interfaces::msg::MoveHand>(
            //     "/hand_control", 10
            // );

            table_pub_ = this->create_publisher<std_msgs::msg::Float64>(
                "/cmd_position", 10
            );
        
            joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
                "joy", 10, std::bind(&JoystickCraneNode::subscribe_joy, this, std::placeholders::_1)
            );

            jointState_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
                "/joint_states", 10, std::bind(&JoystickCraneNode::subscribe_jointState, this, std::placeholders::_1)
            );

            timer_ = this->create_wall_timer(
                10ms, std::bind(&JoystickCraneNode::timer_callback, this)
            );

            timer_param = this->create_wall_timer(
                5s, std::bind(&JoystickCraneNode::timer_param_callback, this)
            );

            this->declare_parameter<double>("GAIN_X", -1.0);
            this->declare_parameter<double>("GAIN_Y", -1.0);
            this->declare_parameter<double>("GAIN_Z", 1.0);
            this->declare_parameter<double>("GAIN_THETA_ANGULAR", 0.5);
            this->declare_parameter<double>("GAIN_Z_ANGULAR", 1.0);
            this->declare_parameter<double>("F_mode", 3.0);
            this->declare_parameter<double>("L_XARM2TCP", 0.25);
            // this->declare_parameter<int>("Hand_ID", 1);
            this->declare_parameter<double>("VEL_THRESHOLD", 0.1);
            this->declare_parameter<double>("AVEL_THRESHOLD", 0.1);
            
            this->get_parameter("GAIN_X", GAIN_X);
            this->get_parameter("GAIN_Y", GAIN_Y);
            this->get_parameter("GAIN_Z", GAIN_Z);
            this->get_parameter("GAIN_THETA_ANGULAR", GAIN_THETA_ANGULAR);
            this->get_parameter("GAIN_Z_ANGULAR", GAIN_Z_ANGULAR);
            this->get_parameter("F_mode", F_mode);
            this->get_parameter("L_XARM2TCP", L_XARM2TCP);
            // this->get_parameter("Hand_ID", HAND_ID);
            this->get_parameter("VEL_THRESHOLD", VEL_THRESHOLD);
            this->get_parameter("AVEL_THRESHOLD", AVEL_THRESHOLD);

            // Request to start_servo
            servo_start_client_ = this->create_client<std_srvs::srv::Trigger>("/servo_server/start_servo");
            servo_start_client_->wait_for_service(std::chrono::seconds(1));
            servo_start_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());

            // Reduest to air_gripper
            hand_control_client_ = this->create_client<std_srvs::srv::SetBool>("airgripper_control");
        }

    private:
        rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr table_pub_;
        
        // rclcpp::Publisher<hand_control_interfaces::msg::MoveHand>::SharedPtr hand_pub_;
        rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr hand_control_client_;

        rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointState_sub_;

        rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr servo_start_client_;

        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::TimerBase::SharedPtr timer_param;

        geometry_msgs::msg::TwistStamped twist_cmd_;
        // hand_control_interfaces::msg::MoveHand hand_cmd_;
        std_msgs::msg::Float64 table_cmd_;

        double GAIN_X, GAIN_Y, GAIN_Z, GAIN_THETA_ANGULAR, GAIN_Z_ANGULAR, F_mode, VEL_THRESHOLD, AVEL_THRESHOLD, L_XARM2TCP;

        // int HAND_ID;

        double al[6] = {al_1, al_2, al_3, al_4, al_5, al_6};
        double off[6] = {off_1, off_2, off_3, off_4, off_5, off_6};
        double joint_pos[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        bool prev_x_button_pressed_ = false;
        bool prev_y_button_pressed_ = false;
        double modeGain = 1.0;

        tf2::Quaternion quaternion_ee;

        void subscribe_joy(const sensor_msgs::msg::Joy::SharedPtr msg) {
            twist_cmd_.header.frame_id = "link_base";
            double limited_msg[6] = {msg->axes[0], msg->axes[1], msg->axes[2], msg->axes[3], msg->axes[4], msg->axes[5]};
            
            // soft limit
            for( int i = 0; i < 4; i++ ){
                if (limited_msg[i] < VEL_THRESHOLD && limited_msg[i] > -VEL_THRESHOLD)
                    limited_msg[i] = 0.0;
            }

            for( int i = 4; i < 6; i++ ){
                if (limited_msg[i] < AVEL_THRESHOLD && limited_msg[i] > -AVEL_THRESHOLD)
                    limited_msg[i] = 0.0;
            }
            
            // Fast mode
            if(msg->buttons[5] == 1 || msg->buttons[4] == 1) { // Right Bumper or Left Bumper
                modeGain = F_mode;
            }
            else {
                modeGain = 1.0;
            }

            // Control Twist.linear
            tf2::Vector3 twist_vel;
                twist_vel.setX(limited_msg[1] * GAIN_X * modeGain);
                twist_vel.setY(limited_msg[0] * GAIN_Y * modeGain);
                twist_vel.setZ(limited_msg[4] * GAIN_Z * modeGain);

            // Control Twist.angular
            tf2::Vector3 base_e;
                base_e.setX(0.0);
                base_e.setY(0.0);
                base_e.setZ(1.0);
            
            tf2::Quaternion qhand_x;
                qhand_x.setW(0.0);
                qhand_x.setX(1.0);
                qhand_x.setY(0.0);
                qhand_x.setZ(0.0);
            qhand_x = quaternion_ee * qhand_x * quaternion_ee.inverse();

            tf2::Vector3 hand_x(qhand_x.getX(), qhand_x.getY(), qhand_x.getZ());
            tf2::Vector3 twist_l = hand_x.cross(base_e);
                twist_l = twist_l / twist_l.length(); // Normalize
            double twist_theta = acos(hand_x.dot(base_e));

            tf2::Quaternion quaternion_delta;
                quaternion_delta.setW(cos(twist_theta * GAIN_THETA_ANGULAR / 2));
                quaternion_delta.setX(twist_l.getX() * sin(twist_theta * GAIN_THETA_ANGULAR / 2));
                quaternion_delta.setY(twist_l.getY() * sin(twist_theta * GAIN_THETA_ANGULAR / 2));
                quaternion_delta.setZ(twist_l.getZ() * sin(twist_theta * GAIN_THETA_ANGULAR / 2));
            
            double delta_avelocity_ = 2.0 * acos(quaternion_delta.getW());
            if(delta_avelocity_ > 1e-6){
                twist_cmd_.twist.angular.x = quaternion_delta.getX() / sin(delta_avelocity_ / 2) * delta_avelocity_;
                twist_cmd_.twist.angular.y = quaternion_delta.getY() / sin(delta_avelocity_ / 2) * delta_avelocity_;
                twist_cmd_.twist.angular.z = quaternion_delta.getZ() / sin(delta_avelocity_ / 2) * delta_avelocity_;
            }

            // Motion Z-axis angular velocity
            double twist_z = ( 1-limited_msg[2]-(1-limited_msg[5]) )* GAIN_Z_ANGULAR * modeGain;
            tf2::Quaternion quaternion_ctrl;
                quaternion_ctrl.setW(cos(twist_z / 2));
                quaternion_ctrl.setX(0.0);
                quaternion_ctrl.setY(0.0);
                quaternion_ctrl.setZ(sin(twist_z / 2));
            
            double ctrl_avelocity_ = 2.0 * acos(quaternion_ctrl.getW());
            double ctrl_angular_velocity_z = 0.0;
            if(ctrl_avelocity_ > 1e-6){
                twist_cmd_.twist.angular.x += quaternion_ctrl.getX() / sin(ctrl_avelocity_ / 2) * ctrl_avelocity_;
                twist_cmd_.twist.angular.y += quaternion_ctrl.getY() / sin(ctrl_avelocity_ / 2) * ctrl_avelocity_;
                ctrl_angular_velocity_z = quaternion_ctrl.getZ() / sin(ctrl_avelocity_ / 2) * ctrl_avelocity_;
                twist_cmd_.twist.angular.z += ctrl_angular_velocity_z;
            }

            tf2::Quaternion quaternion_twist_vel;
                quaternion_twist_vel.setW(0.0);
                quaternion_twist_vel.setX(0.0);
                quaternion_twist_vel.setY(L_XARM2TCP * ctrl_angular_velocity_z);
                quaternion_twist_vel.setZ(0.0);

            quaternion_twist_vel = quaternion_ee * quaternion_twist_vel * quaternion_ee.inverse();

            twist_vel.setX( twist_vel.getX() + quaternion_twist_vel.getX() );
            twist_vel.setY( twist_vel.getY() + quaternion_twist_vel.getY() );
            twist_vel.setZ( twist_vel.getZ() + quaternion_twist_vel.getZ() );

            // Assign to twist_cmd
            twist_cmd_.twist.linear.x = twist_vel.getX();
            twist_cmd_.twist.linear.y = twist_vel.getY();
            twist_cmd_.twist.linear.z = twist_vel.getZ();

            // // Lower limit
            // if (twist_cmd_.twist.linear.x < VEL_THRESHOLD && twist_cmd_.twist.linear.x > -VEL_THRESHOLD)
            //     twist_cmd_.twist.linear.x = 0.0;
            // if (twist_cmd_.twist.linear.y < VEL_THRESHOLD && twist_cmd_.twist.linear.y > -VEL_THRESHOLD)
            //     twist_cmd_.twist.linear.y = 0.0;
            // if (twist_cmd_.twist.linear.z < VEL_THRESHOLD && twist_cmd_.twist.linear.z > -VEL_THRESHOLD)
            //     twist_cmd_.twist.linear.z = 0.0;

            // if(twist_cmd_.twist.angular.x < AVEL_THRESHOLD && twist_cmd_.twist.angular.x > -AVEL_THRESHOLD)
            //     twist_cmd_.twist.angular.x = 0.0;
            // if(twist_cmd_.twist.angular.y < AVEL_THRESHOLD && twist_cmd_.twist.angular.y > -AVEL_THRESHOLD)
            //     twist_cmd_.twist.angular.y = 0.0;
            // if(twist_cmd_.twist.angular.z < AVEL_THRESHOLD && twist_cmd_.twist.angular.z > -AVEL_THRESHOLD)
            //     twist_cmd_.twist.angular.z = 0.0;

            // Move Open Hand
            // if(msg->buttons[0] == 1) { // Button A
            //     hand_cmd_.id = HAND_ID;
            //     hand_cmd_.state = 'C'; // Open
            // }
            // else if(msg->buttons[1] == 1) { // Button B
            //     hand_cmd_.id = HAND_ID;
            //     hand_cmd_.state = 'O'; // Close
            // }

            // Move Air Gripper
            if (msg->buttons[0] == 1) { // Button A
                call_hand_control_service(true); // Close
            }
            else if (msg->buttons[1] == 1) { // Button B
                call_hand_control_service(false); // Open
            }

            // Turn table control (trigger only on button press edge)
            const bool x_button_pressed = (msg->buttons.size() > 2 && msg->buttons[2] == 1);
            const bool y_button_pressed = (msg->buttons.size() > 3 && msg->buttons[3] == 1);

            if (x_button_pressed && !prev_x_button_pressed_) { // Button X
                table_cmd_.data += M_PI / 2;
            }
            else if (y_button_pressed && !prev_y_button_pressed_) { // Button Y
                table_cmd_.data -= M_PI / 2;
            }

            prev_x_button_pressed_ = x_button_pressed;
            prev_y_button_pressed_ = y_button_pressed;
        }

        void subscribe_jointState(const sensor_msgs::msg::JointState::SharedPtr msg) {
            // Get joint positions
            for (int i = 0; i < 6; i++) {
                joint_pos[i] = msg->position[i];
            }

            // Calculate the quaternions for the end effector
            quaternion_ee.setW(1.0);
            quaternion_ee.setX(0.0);
            quaternion_ee.setY(0.0);
            quaternion_ee.setZ(0.0);

            for (int i = 0; i < 6; i++) {
                tf2::Quaternion qua_a, qua_o, qua_th;

                qua_a.setW(cos(al[i] / 2));
                qua_a.setX(sin(al[i] / 2));
                qua_a.setY(0.0);
                qua_a.setZ(0.0);

                qua_o.setW(cos(off[i] / 2));
                qua_o.setX(0.0);
                qua_o.setY(0.0);
                qua_o.setZ(sin(off[i] / 2));

                qua_th.setW(cos(joint_pos[i] / 2));
                qua_th.setX(0.0);
                qua_th.setY(0.0);
                qua_th.setZ(sin(joint_pos[i] / 2));

                quaternion_ee = quaternion_ee * qua_a * qua_o * qua_th;
            }

            // RCLCPP_INFO(this->get_logger(), "Quaternion EE: [%f, %f, %f, %f]",
            //     quaternion_ee.getX(), quaternion_ee.getY(), quaternion_ee.getZ(), quaternion_ee.getW());
        }

        void call_hand_control_service(bool close) {
            auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
            request->data = close;

            auto result = hand_control_client_->async_send_request(request);
        }

        void timer_callback() {
            twist_cmd_.header.stamp = this->now();

            twist_pub_->publish(twist_cmd_);
            // hand_pub_->publish(hand_cmd_);
            table_pub_->publish(table_cmd_);
        }

        void timer_param_callback() {
            GAIN_X = this->get_parameter("GAIN_X").as_double();
            GAIN_Y = this->get_parameter("GAIN_Y").as_double();
            GAIN_Z = this->get_parameter("GAIN_Z").as_double();
            GAIN_THETA_ANGULAR = this->get_parameter("GAIN_THETA_ANGULAR").as_double();
            GAIN_Z_ANGULAR = this->get_parameter("GAIN_Z_ANGULAR").as_double();
            L_XARM2TCP = this->get_parameter("L_XARM2TCP").as_double();
            // HAND_ID = this->get_parameter("Hand_ID").as_int();
        }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<JoystickCraneNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
