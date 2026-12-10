#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import Joy
from controller_manager_msgs.srv import SwitchController, SwitchControllerRequest

class ControllerSwitcher:
    def __init__(self):
        rospy.init_node('gamepad_controller_switcher')
        
        # Hangi tuşların hangi kontrolcüye geçeceğini belirleyelim
        # GamePad_node.cpp'deki SDL2 haritalamanıza göre buton indekslerini ayarlayın.
        # Örneğin: 0 (A/Çarpı), 1 (B/Yuvarlak), vb.
        self.BTN_A = 0 # A (Çarpı) tuşuna basınca Squat'a geçsin
        self.BTN_CIRCLE = 1 # Yuvarlak (B) tuşu
        self.BTN_TRIANGLE = 2 # Üçgen (Y) tuşu
        self.BTN_LB = 4 # X (Kare) tuşuna basınca Yürüyüşe geçsin
        self.BTN_PS = 10; # PS button on playstation controller

        self.prev_buttons = []
        self.prev_SQUAT_CMD = False
        self.prev_WBC_CMD = False
        self.prev_DAMPING_CMD = False
        self.prev_HELP_CMD = False
        
        # Mevcut çalışan kontrolcüyü takip edelim
        self.current_controller = None
        
        # Servisin hazır olmasını bekle
        rospy.loginfo("Waiting for /controller_manager/switch_controller service...")
        rospy.wait_for_service('/controller_manager/switch_controller')
        self.switch_srv = rospy.ServiceProxy('/controller_manager/switch_controller', SwitchController)
        rospy.loginfo("Service found!")

        # Başlangıçta varsayılan kontrolcüyü (Squat) başlatalım
        # rospy.loginfo(f"Starting default controller: {self.current_controller}")
        # self.call_switch_service(start=[self.current_controller], stop=[])

        # Joy mesajlarını dinle
        rospy.Subscriber('/joy', Joy, self.joy_callback)
        rospy.loginfo("Ready to switch controllers via GamePad!")

    def joy_callback(self, msg):
        self.SQUAT_CMD = msg.buttons[self.BTN_A] and msg.buttons[self.BTN_LB]
        self.WBC_CMD = msg.buttons[self.BTN_TRIANGLE] and msg.buttons[self.BTN_LB]
        self.DAMPING_CMD = msg.buttons[self.BTN_CIRCLE] and msg.buttons[self.BTN_LB]
        self.HELP_CMD = msg.buttons[self.BTN_PS]
        if not self.prev_buttons:
            self.prev_buttons = msg.buttons
            self.prev_SQUAT_CMD = self.SQUAT_CMD
            self.prev_WBC_CMD = self.WBC_CMD
            self.prev_DAMPING_CMD = self.DAMPING_CMD
            self.prev_HELP_CMD = self.HELP_CMD
            return

        # HELP FONKSIYONU
        if self.HELP_CMD == 1 and self.prev_HELP_CMD == 0:
            self.print_help_info()
        
        # SQUAT KONTROLCÜSÜNE GEÇİŞ (Buton 0 - A)
        if self.SQUAT_CMD == 1 and self.prev_SQUAT_CMD == 0:
            if self.current_controller != 'controllers/go2_squat_controller':
                stop_list = [self.current_controller] if self.current_controller is not None else []
                self.call_switch_service(
                    start=['controllers/go2_squat_controller'], 
                    stop=stop_list
                )
                self.current_controller = 'controllers/go2_squat_controller'
            else:
                rospy.loginfo("Already running go2_squat_controller!")

        # WBC KONTROLCÜSÜNE GEÇİŞ (L1 + Üçgen)
        if self.WBC_CMD == 1 and self.prev_WBC_CMD == 0:
            if self.current_controller != 'controllers/go2_wbc_controller':
                stop_list = [self.current_controller] if self.current_controller is not None else []
                self.call_switch_service(
                    start=['controllers/go2_wbc_controller'],
                    stop=stop_list
                )
                self.current_controller = 'controllers/go2_wbc_controller'
            else:
                rospy.loginfo("Already running go2_wbc_controller!")

        # DAMPING MODE KONTROLCÜSÜNE GEÇİŞ (L1 + Yuvarlak)
        if self.DAMPING_CMD == 1 and self.prev_DAMPING_CMD == 0:
            if self.current_controller != 'controllers/go2_damping_mode':
                stop_list = [self.current_controller] if self.current_controller is not None else []
                self.call_switch_service(
                    start=['controllers/go2_damping_mode'],
                    stop=stop_list
                )
                self.current_controller = 'controllers/go2_damping_mode'
            else:
                rospy.loginfo("Already running go2_damping_mode!")


        # Önceki buton durumunu güncelle
        self.prev_buttons = msg.buttons
        self.prev_SQUAT_CMD = self.SQUAT_CMD
        self.prev_WBC_CMD = self.WBC_CMD
        self.prev_DAMPING_CMD = self.DAMPING_CMD
        self.prev_HELP_CMD = self.HELP_CMD

    def call_switch_service(self, start, stop):
        rospy.loginfo(f"Switching controllers... Starting: {start}, Stopping: {stop}")
        
        req = SwitchControllerRequest()
        req.start_controllers = start
        req.stop_controllers = stop
        req.strictness = SwitchControllerRequest.STRICT # Biri hata verirse işlemi iptal et
        req.start_asap = False
        req.timeout = 0.0 
        
        try:
            resp = self.switch_srv(req)
            if resp.ok:
                rospy.loginfo("Controller switch successful!")
            else:
                rospy.logwarn("Controller switch failed! Check if the controller is loaded.")
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")

    def print_help_info(self):
        print("\n\n\n")
        print("**************** BUTTON CONFIGURATIONS ****************")
        print("*                                                     *")
        print("*  L1 + X ------------------> Start Squat Controller  *")
        print("*       Square -------------> Stand robot up          *")
        print("*       Circle -------------> Sit robot down          *")
        print("*  L1 + Triangle -----------> Start WBC Controller    *")
        print("*  L1 + Circle -------------> Start Damping Mode      *")
        print("*                                                     *")
        print("*  PS Button ---------------> Show this help          *")
        print("*******************************************************")
        print("\n\n\n")
        return

if __name__ == '__main__':
    try:
        ControllerSwitcher()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass