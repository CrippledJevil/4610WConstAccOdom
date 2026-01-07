#include "vex.h"
#include "utils.h"
#include <vector>

struct modifierToggle{
    const vex::controller::button* buttonPtr;
    bool isActive;
    modifierToggle(const vex::controller::button& button, bool active) : buttonPtr(&button), isActive(active) {}
    modifierToggle(const vex::controller::button& button) : buttonPtr(&button), isActive(false) {}
    modifierToggle() : buttonPtr(nullptr), isActive(false) {}
};

struct modifierVal{
    modifierToggle* togglePtr;
    bool value;
    modifierVal(bool val, modifierToggle& toggle) : value(val), togglePtr(&toggle) {}
};

struct motorVal{
    float speed;
    vex::motor* motorPtr;
    motorVal(float spd, vex::motor& motor) : speed(spd), motorPtr(&motor) {}
};

struct pneumaticVal{
    bool value;
    vex::digital_out* pistonPtr;
    pneumaticVal(bool val, vex::digital_out& piston) : value(val), pistonPtr(&piston) {}
};

struct intakeSetting{
    std::vector<motorVal> motorSettings;
    std::vector<pneumaticVal> pneumaticSettings;
    const vex::controller::button* controlButton;
    std::vector<modifierVal> modifierSettings;
    intakeSetting(std::vector<motorVal> motors, std::vector<pneumaticVal> pneumatics, const vex::controller::button* button, std::vector<modifierVal> modifiers)
        : motorSettings(motors), pneumaticSettings(pneumatics), controlButton(button), modifierSettings(modifiers) {}
    intakeSetting(std::vector<motorVal> motors, std::vector<pneumaticVal> pneumatics, const vex::controller::button* button)
        : motorSettings(motors), pneumaticSettings(pneumatics), controlButton(button), modifierSettings({}) {}
    intakeSetting(std::vector<motorVal> motors, std::vector<pneumaticVal> pneumatics)
        : motorSettings(motors), pneumaticSettings(pneumatics), controlButton(nullptr), modifierSettings({}) {}
};

class IntakeMgr{
    public:
        IntakeMgr(std::vector<intakeSetting> modes) : intakeModes(modes) {
            intakeControlThread = vex::thread(&IntakeMgr::intakeControlLoop, this);
        };
        void startDriverIntakeControl();
        int intakeSet = intakeModes.size()-1; //Default to Stop
    private:
        std::vector<intakeSetting> intakeModes;
        vex::thread intakeControlThread;
        vex::thread driverIntakeControlThread;
        static void intakeControlLoop(void* arg);
        static void driverIntakeControlLoop(void* arg);
        static void findAndSetIntakeMode(intakeSetting mode, void* arg);
};