import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

# ROS2 Messages
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState


from rci_interfaces.action import SE3, JointPosture

# CMD Shell
import cmd

class bcolors:
    HEADER = '\033[95m'
    OKBLUE = '\033[94m'
    OKGREEN = '\033[92m'
    WARNING = '\033[93m'
    FAIL = '\033[91m'
    ENDC = '\033[0m'
    BOLD = '\033[1m'
    UNDERLINE = '\033[4m'

class Client(cmd.Cmd, Node):
    intro = bcolors.OKBLUE + "Welcome to the control suite shell.\nType help or ? to list commands.\n" + bcolors.ENDC
    prompt = "(csuite) "

    def __init__(self):
        # rclpy.init()은 외부(main)에서 호출됨을 가정
        cmd.Cmd.__init__(self)
        Node.__init__(self, "rci_action_client")
        
        # 1. SE3 Action Client 설정
        self.se3_client = ActionClient(self, SE3, "/rci_action_manager/se3_control")
        self.get_logger().info('Waiting for SE3 action server...')
        self.se3_client.wait_for_server()
        
        # 2. JointPosture Action Client 설정
        self.joint_client = ActionClient(self, JointPosture, "/rci_action_manager/joint_posture_control")
        self.get_logger().info('Waiting for JointPosture action server...')
        self.joint_client.wait_for_server()

    def do_se3(self, arg):
        """Send a goal to the SE3 action server."""
        goal_msg = SE3.Goal()

        # Left/Right Target Pose 설정
        # 배열 순서: [Left, Right] (Controller 설정에 따름)
        goal_msg.target_poses = [self.create_pose(x=0.2, y=0.0, z=0.0)]
        
        # Duration 및 옵션 설정
        goal_msg.durations = [5.0]
        goal_msg.relative = True
        goal_msg.wholebody = False

        self.send_action_goal(self.se3_client, goal_msg)

    def do_home(self, arg):
        """Send a goal to the JointPosture action server."""
        goal_msg = JointPosture.Goal()

        # Left/Right Joint State 설정 (예시 데이터)
        joint_l = JointState()
        joint_l.position = [0.0, -0.785398163, 0.0, -2.35619449, 0.0, 1.57079632679,0.785398163397]
        
        joint_r = JointState()
        joint_r.position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        goal_msg.target_joints = [joint_l]
        goal_msg.durations = [10.0]

        self.send_action_goal(self.joint_client, goal_msg)
    


    def do_joint(self, arg):
        """Send a goal to the JointPosture action server."""
        goal_msg = JointPosture.Goal()

        # Left/Right Joint State 설정 (예시 데이터)
        joint_l = JointState()
        joint_l.position = [0.0,  0.0, 0.0,  1.0, 0.0, 0.0, 0.0]
        
        joint_r = JointState()
        joint_r.position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        goal_msg.target_joints = [joint_l]
        goal_msg.durations = [10.0]

        self.send_action_goal(self.joint_client, goal_msg)

    def do_zero_position(self, arg):
        """Send a goal to the JointPosture action server."""
        goal_msg = JointPosture.Goal()

        # Left/Right Joint State 설정 (예시 데이터)
        joint_l = JointState()
        joint_l.position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        
        joint_r = JointState()
        joint_r.position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        goal_msg.target_joints = [joint_l]
        goal_msg.durations = [10.0]

        self.send_action_goal(self.joint_client, goal_msg)

    def create_pose(self, x=0.0, y=0.0, z=0.0, qw=1.0):
        """Pose 메시지 생성을 위한 헬퍼 함수"""
        p = Pose()
        p.position.x = x
        p.position.y = y
        p.position.z = z
        p.orientation.w = qw
        return p

    def send_action_goal(self, client, goal_msg):
        """공통 액션 송신 로직"""
        self.get_logger().info('Sending goal...')
        
        send_goal_future = client.send_goal_async(
            goal_msg, 
            feedback_callback=self.feedback_callback
        )
        
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().info(bcolors.FAIL + 'Goal rejected :(' + bcolors.ENDC)
            return

        self.get_logger().info(bcolors.OKGREEN + 'Goal accepted :)' + bcolors.ENDC)
        
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        
        result = get_result_future.result().result
        self.get_logger().info(f'Final Result (is_completed): {result.is_completed}')

    def feedback_callback(self, feedback_msg):
        """피드백 수신 시 호출"""
        progress = feedback_msg.feedback.percent_complete
        self.get_logger().info(f"[Feedback] Progress: {progress:.2f}%")

    def do_quit(self, arg):
        """Exit the shell."""
        return True

def main(args=None):
    rclpy.init(args=args)
    client = Client()
    try:
        client.cmdloop()
    except KeyboardInterrupt:
        pass
    finally:
        client.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()