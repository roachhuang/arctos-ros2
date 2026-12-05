ros2 action list -t
ros2 action info <pkg name>
ros2 interface show turtlesim/action/RotateAbsolute

# To utilize our custom interface, we simply import it into our nodes and employ it as if it were a standard interface.
    Python import syntax:
        from arctos_interfaces.msg import PoseCommand
        from arctos_interfaces.action import Alexa

. install/setup.bash
ros2 interface show arctos_interfaces/msg/PoseCommand
ros2 interface show arctos_interfaces/action/Alexa

ros2 pkg create py_actions --build-type ament_python --dependencies rclpy arctos_interfaces


test:
    ros2 run py_actions fibonacci_server 
    ros2 action send_goal <action_name> <action msg type> "{ '<goal msg name>' : <value>}"
    ros2 action send_goal fibonacci_action example_interfaces/action/Fibonacci "{ 'order' : 5}" 
    ros2 run py_actions fibonacci_client --ros-args -p order:=5

    1. bringup sim: src/arctos_bringup/scripts/gz.sh
    2. ros2 run arctos_remote task_server
    3. ros2 run arctos_remote alexa_interface.py
       (or 2+3 together: ros2 launch arctos_remote alexa.launch.py)
    4. ngrok http 5000
    5. go https://developer.amazon.com/alexa/console/ask/build/custom/amzn1.ask.skill.5ca425f2-b353-40da-9616-c6f013688a23/development/en_US/endpoint
        to update defalut region based on forwarding url.
    6. https://developer.amazon.com/alexa/console/ask/test/amzn1.ask.skill.5ca425f2-b353-40da-9616-c6f013688a23/development/en_US
        'activate roach' to activate robotarm, and say, 'go home' to move robotarm.
    or use cmd line
    ros2 action send_goal /task_server arctos_interfaces/action/Alexa "{task_number: 1}"
    