#include "legged_common/GamePad.hpp"

GamePad::GamePad() {
    vBody.setZero();
    wBody.setZero();
    zCom = initZc;

    for(int i=0; i<14; i++) prev_button_state[i] = 0;
    for(int i=0; i<8; i++) prev_axes_state[i] = 0.0;
    
    joy_sub = nh.subscribe<sensor_msgs::Joy>("/joy", 1, &GamePad::joyCallback, this);
}

void GamePad::joyCallback(const sensor_msgs::Joy::ConstPtr& msg) {
    vX = LPF<double>(msg->axes[1], vX, 2*M_PI*0.2, 0.01);
    vY = LPF<double>(msg->axes[0], vY, 2*M_PI*0.2, 0.01);
    wZ = LPF<double>(msg->axes[3], wZ, 2*M_PI*0.2, 0.01);
    
    if(msg->buttons[9] == 1 && prev_button_state[9] == 0) { 
        walkEnable = !walkEnable;
        std::cout << (walkEnable ? "Walking mode enabled!" : "Walking mode disabled!") << std::endl;
    }

    if(fabs(msg->axes[6]) == 1 && prev_axes_state[6] == 0 && gaitChangeAllowed) {
        selectedGait -= msg->axes[6];
        if(selectedGait > 5) selectedGait = 1;
        else if(selectedGait < 1) selectedGait = 5;
    }
    

    // walkEnable false: Stand without a command, the selected gait while the sticks command a motion.
    // Two thresholds on the stick deflection (0..1) so that the gait does not toggle around one value.
    const double cmd = std::max({std::abs(vX), std::abs(vY), std::abs(wZ)});
    if(cmd > 0.10) cmdActive = true;
    else if(cmd < 0.03) cmdActive = false;

    if(walkEnable || cmdActive || pushActive) gait = selectedGait;
    else gait = 0;

    const double vMax[6] = {0.0, 1.0, 1.0, 2.0, 1.0, 1.0};   // Stand, Trot Walk, Trot, Trot Run, Pronk, Bound
    vBody << vMax[gait]*vX, 0.5*vY, 0.0;
    wBody << 0.0, 0.0, wZ;
    zCom = initZc;

    prev_button_state[9] = msg->buttons[9];
    prev_axes_state[6] = msg->axes[6];
}

void GamePad::init() {
    walkEnable = false;
    cmdActive = false;
    pushActive = false;
    selectedGait = 1;
    gait = 1;
}

void GamePad::reset() {
    walkEnable = false;
    cmdActive = false;
    pushActive = false;
    gait = 0;
    selectedGait = 1;
    gaitChangeAllowed = true;
    vBody.setZero();
    wBody.setZero();
    cmdJoy[0] = 0.0; cmdJoy[1] = 0.0; cmdJoy[2] = 0.0; cmdJoy[3] = initZc;
    
    for(int i=0; i<14; i++) prev_button_state[i] = 0;
    for(int i=0; i<8; i++) prev_axes_state[i] = 0.0;
}

double GamePad::mapVal(double inVal, double inMax, double inMin, double outMax, double outMin) { 
    double mappedVal = (inVal - inMin)*((outMax-outMin)/(inMax - inMin)) + outMin;
    return mappedVal;
}