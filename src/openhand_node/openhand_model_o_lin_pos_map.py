#!/usr/bin/env python3
"""

Author(s):

TODO:

"""

# # Standart libraries:
import rospy
import numpy as np

# # Third party libraries:
import hands

# # Standart messages and services:
from std_msgs.msg import (
    Bool,
    Float32,
    Float32MultiArray,
)

# # Third party messages and services:


class OpenHandModelO:
    """

    """

    def __init__(
        self,
        node_name,
    ):
        """

        """

        # # Private CONSTANTS:
        # NOTE: By default all new class CONSTANTS should be private.
        self.__NODE_NAME = node_name

        self.__GLOVE_POSE_LIMITS = {
            'index': {
                'min': np.inf,
                'max': -np.inf,
            },
            'middle': {
                'min': np.inf,
                'max': -np.inf,
            },
            'thumb': {
                'min': np.inf,
                'max': -np.inf,
            },
        }

        self.__FINGER_POSE_LIMITS = {
            'index': {
                'min': 0.0,
                'max': 0.5,
            },
            'middle': {
                'min': 0.0,
                'max': 0.5,
            },
            'thumb': {
                'min': 0.0,
                'max': 0.5,
            },
        }

        # Low-pass filter state (initialized to zero or current value later)
        self.__finger_pose_filtered = {
            'index': 0.0,
            'middle': 0.0,
            'thumb': 0.0,
        }

        # smoothing factor (tune this)
        self.__alpha = 0.15

        self.__T = hands.Model_O(
            "/dev/ttyUSB0",
            1,
            4,
            3,
            2,
            "XM",
            0.0,
            0.3,
            -0.27,
            0.28,
        )


        # # Public CONSTANTS:

        # # Private variables:
        # NOTE: By default all new class variables should be private.
        self.__adduct = 0.0
        self.__glove_pose = {
            'index': 0.0,
            'middle': 0.0,
            'thumb': 0.0,
        }
        self.__finger_pose = {
            'index': 0.0,
            'middle': 0.0,
            'thumb': 0.0,
        }

        # # Public variables:

        # # Initialization and dependency status topics:
        self.__is_initialized = False
        self.__dependency_initialized = False

        self.__node_is_initialized = rospy.Publisher(
            f'{self.__NODE_NAME}/is_initialized',
            Bool,
            queue_size=1,
        )

        # NOTE: Specify dependency initial False initial status.
        self.__dependency_status = {}

        # NOTE: Specify dependency is_initialized topic (or any other topic,
        # which will be available when the dependency node is running properly).
        self.__dependency_status_topics = {}

        # self.__dependency_status_topics['<dependency_node_name>'] = (
        #     rospy.Subscriber(
        #         f'/<dependency_node_name>/is_initialized',
        #         Bool,
        #         self.__dependency_name_callback,
        #     )
        # )

        # # Service provider:
        # rospy.Service(
        #     f'{self.__NODE_NAME}/<service_name1>',
        #     SetBool,
        #     self.__service_name1_handler,
        # )

        # # Service subscriber:
        # self.__service = rospy.ServiceProxy(
        #     '/<service_name2>',
        #     ServiceType2,
        # )

        # # Topic publisher:
        self.__finger_poses = rospy.Publisher(
            f'{self.__NODE_NAME}/finger_poses',
            Float32MultiArray,
            queue_size=1,
        )

        # # Topic subscriber:
        rospy.Subscriber(
            f'/fingersPos1',
            Float32MultiArray,
            self.__glove_finger_pose_callback,
        )


    # # Dependency status callbacks:
    # def __dependency_name_callback(self, message):
    #     """Monitors <node_name>/is_initialized topic.

    #     """

    #     # self.__dependency_status['dependency_node_name'] = message.data


    # # Service handlers:
    # def __service_name1_handler(self, request):
    #     """

    #     """

    #     response = True

    #     return response


    # # Topic callbacks:
    def __glove_finger_pose_callback(self, message):
        """

        """

        self.__glove_pose['thumb'] = message.data[0]
        self.__glove_pose['index'] = message.data[1]
        self.__glove_pose['middle'] = message.data[2]
        # rospy.loginfo_throttle(1, self.__finger_pose)


    def __send_motor_commands(self):
        """Calls <some_function> on each timer callback with 100 Hz frequency.

        """

        if not self.__is_initialized:
            return

        self.__T.moveMotor(0, self.__adduct)
        self.__T.moveMotor(1, self.__finger_pose['index'])
        #self.__T.moveMotor(2, self.__finger_pose['index'])
        self.__T.moveMotor(2, self.__finger_pose['middle'])
        self.__T.moveMotor(3, self.__finger_pose['thumb'])


    # # Private methods:
    # NOTE: By default all new class methods should be private.
    def __check_initialization(self):
        """
        Monitors nodes' dependency status by checking if dependency's
        is_initialized topic has at most one publisher (this ensures that
        dependency node is alive and does not have any duplicates) and that it
        publishes True. If dependency's status was True, but get_num_connections
        is not equal to 1, this means that the connection is lost and emergency
        actions should be performed.

        Once all dependencies are initialized and additional criteria met, the
        nodes' is_initialized status changes to True. This status can change to
        False any time to False if some criteria are no longer met.
        """

        self.__dependency_initialized = True

        for key in self.__dependency_status:
            if self.__dependency_status_topics[key].get_num_connections() != 1:
                if self.__dependency_status[key]:
                    rospy.logerr(
                        (f'{self.__NODE_NAME}: '
                         f'lost connection to {key}!')
                    )

                    # # Emergency actions on lost connection:
                    # NOTE (optionally): Add code, which needs to be executed if
                    # connection to any of dependencies was lost.

                self.__dependency_status[key] = False

            if not self.__dependency_status[key]:
                self.__dependency_initialized = False

        if not self.__is_initialized:

            rospy.loginfo('Close fingers and press any key...')
            input()
            self.__GLOVE_POSE_LIMITS['thumb']['max'] = self.__glove_pose['thumb']
            self.__GLOVE_POSE_LIMITS['index']['max'] = self.__glove_pose['index']
            self.__GLOVE_POSE_LIMITS['middle']['max'] = self.__glove_pose['middle']

            rospy.loginfo('Open fingers and press any key...')
            input()
            self.__GLOVE_POSE_LIMITS['thumb']['min'] = self.__glove_pose['thumb']
            self.__GLOVE_POSE_LIMITS['index']['min'] = self.__glove_pose['index']
            self.__GLOVE_POSE_LIMITS['middle']['min'] = self.__glove_pose['middle']

            print(f'Glove pose limits: {self.__GLOVE_POSE_LIMITS}')
            print(f'Gripper finger pose limits: {self.__FINGER_POSE_LIMITS}')

        if not self.__dependency_initialized:
            waiting_for = ''
            for key in self.__dependency_status:
                if not self.__dependency_status[key]:
                    waiting_for += f'\n- waiting for {key} node...'

            rospy.logwarn_throttle(
                15,
                (
                    f'{self.__NODE_NAME}:'
                    f'{waiting_for}'
                    # f'\nMake sure those dependencies are running properly!'
                ),
            )

        # NOTE (optionally): Add more initialization criterea if needed.
        if (self.__dependency_initialized):
            if not self.__is_initialized:
                rospy.loginfo(f'\033[92m{self.__NODE_NAME}: ready.\033[0m',)

                self.__is_initialized = True

        else:
            if self.__is_initialized:
                # NOTE (optionally): Add code, which needs to be executed if the
                # nodes's status changes from True to False.

                pass

            self.__is_initialized = False

        self.__node_is_initialized.publish(self.__is_initialized)


    def map(self, inputVal, inputValMax, inputValMin, outputValMax, outputValMin):
        outputVal = (((inputVal - inputValMin) / (inputValMax - inputValMin)) * (outputValMax - outputValMin)) + float(outputValMin)
        if outputVal > outputValMax:
            return outputValMax
        elif outputVal < outputValMin:
            return outputValMin
        else:
            return outputVal


    # def __update_gripper_finger_poses(self):
    #     """

    #     """

    #     self.__finger_pose['index'] = self.map(
    #         self.__glove_pose['index'],
    #         self.__GLOVE_POSE_LIMITS['index']['max'],
    #         self.__GLOVE_POSE_LIMITS['index']['min'],
    #         self.__FINGER_POSE_LIMITS['index']['max'],
    #         self.__FINGER_POSE_LIMITS['index']['min'],
    #     )

    #     self.__finger_pose['middle'] = self.map(
    #         self.__glove_pose['middle'],
    #         self.__GLOVE_POSE_LIMITS['middle']['max'],
    #         self.__GLOVE_POSE_LIMITS['middle']['min'],
    #         self.__FINGER_POSE_LIMITS['middle']['max'],
    #         self.__FINGER_POSE_LIMITS['middle']['min'],
    #     )

    #     self.__finger_pose['thumb'] = self.map(
    #         self.__glove_pose['thumb'],
    #         self.__GLOVE_POSE_LIMITS['thumb']['max'],
    #         self.__GLOVE_POSE_LIMITS['thumb']['min'],
    #         self.__FINGER_POSE_LIMITS['thumb']['max'],
    #         self.__FINGER_POSE_LIMITS['thumb']['min'],
    #     )


    def __update_gripper_finger_poses(self):
        """

        """

        # --- RAW MAPPED VALUES ---
        index_raw = self.map(
            self.__glove_pose['index'],
            self.__GLOVE_POSE_LIMITS['index']['max'],
            self.__GLOVE_POSE_LIMITS['index']['min'],
            self.__FINGER_POSE_LIMITS['index']['max'],
            self.__FINGER_POSE_LIMITS['index']['min'],
        )

        middle_raw = self.map(
            self.__glove_pose['middle'],
            self.__GLOVE_POSE_LIMITS['middle']['max'],
            self.__GLOVE_POSE_LIMITS['middle']['min'],
            self.__FINGER_POSE_LIMITS['middle']['max'],
            self.__FINGER_POSE_LIMITS['middle']['min'],
        )

        thumb_raw = self.map(
            self.__glove_pose['thumb'],
            self.__GLOVE_POSE_LIMITS['thumb']['max'],
            self.__GLOVE_POSE_LIMITS['thumb']['min'],
            self.__FINGER_POSE_LIMITS['thumb']['max'],
            self.__FINGER_POSE_LIMITS['thumb']['min'],
        )

        # --- LOW PASS FILTER (EMA) ---
        a = self.__alpha

        self.__finger_pose_filtered['index'] = (
            a * index_raw +
            (1 - a) * self.__finger_pose_filtered['index']
        )

        self.__finger_pose_filtered['middle'] = (
            a * middle_raw +
            (1 - a) * self.__finger_pose_filtered['middle']
        )

        self.__finger_pose_filtered['thumb'] = (
            a * thumb_raw +
            (1 - a) * self.__finger_pose_filtered['thumb']
        )

        # --- STORE FILTERED VALUES ---
        self.__finger_pose['index'] = self.__finger_pose_filtered['index']
        self.__finger_pose['middle'] = self.__finger_pose_filtered['middle']
        self.__finger_pose['thumb'] = self.__finger_pose_filtered['thumb']


    def __publish_finger_poses(self):
        """

        """

        message = Float32MultiArray()
        #message.data = [self.__finger_pose['index'], self.__finger_pose['index'], self.__finger_pose['thumb']]
        message.data = [self.__finger_pose['index'], self.__finger_pose['middle'], self.__finger_pose['thumb']]

        self.__finger_poses.publish(message)


    # # Public methods:
    # NOTE: By default all new class methods should be private.
    def main_loop(self):
        """

        """

        if not self.__is_initialized:
            self.__check_initialization()

        # NOTE: Add code (function calls), which has to be executed once the
        # node was successfully initialized.

        self.__update_gripper_finger_poses()
        self.__publish_finger_poses()
        self.__send_motor_commands()

        rospy.loginfo_throttle(1, (self.__finger_pose))


    def node_shutdown(self):
        """

        """

        rospy.loginfo_once(f'{self.__NODE_NAME}: node is shutting down...',)

        # NOTE: Add code, which needs to be executed on nodes' shutdown here.
        # Publishing to topics is not guaranteed, use service calls or
        # set parameters instead.

        rospy.loginfo_once(f'{self.__NODE_NAME}: node has shut down.',)


def main():
    """

    """

    # # Default node initialization.
    # This name is replaced when a launch file is used.
    rospy.init_node(
        'openhand_model_o',
        log_level=rospy.INFO,  # rospy.DEBUG to view debug messages.
    )

    rospy.loginfo('\n\n\n\n\n')  # Add whitespaces to separate logs.

    # # ROS launch file parameters:
    node_name = rospy.get_name()

    node_frequency = rospy.get_param(
        param_name=f'{rospy.get_name()}/node_frequency',
        default=100,
    )

    class_instance = OpenHandModelO(node_name=node_name,)

    rospy.on_shutdown(class_instance.node_shutdown)
    node_rate = rospy.Rate(node_frequency)

    while not rospy.is_shutdown():
        class_instance.main_loop()
        node_rate.sleep()


if __name__ == '__main__':
    main()
