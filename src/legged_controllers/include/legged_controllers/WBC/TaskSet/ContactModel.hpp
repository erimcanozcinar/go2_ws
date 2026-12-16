#ifndef CONTACT_MODEL_HPP
#define CONTACT_MODEL_HPP

#include <array>
#include <vector>
#include "Eigen/Dense"
#include "legged_common/kinematics.hpp"
#include "legged_estimator/StateEstimator.hpp"
#include "legged_common/DataTypes.hpp"

class ContactModel {
    public:
    static constexpr int nLeg = 4;
    static constexpr int nu = 18;

    explicit ContactModel(Robot<double>* _model, RobotStates* _lowStates, EstimatorData* _estData);

    void update(const std::array<int, 4>& contactStates);

    // Tüm bacaklar (swing ayak görevleri için de kullanılabilir)
    const Eigen::MatrixXd& getLegContactJac(int leg) const { return JcLeg[leg]; }   // J 3x18, dünya çerçevesi
    const Eigen::MatrixXd& getLegContactJacDot(int leg) const { return dJcLeg[leg]; }    // J̇ 3x18 dünya çerçevesi

    // Yere basan bacaklar, yığılmış
    int getNumContacts() const { return static_cast<int>(stance.size()); }
    const std::vector<int>& getStanceLegs() const { return stance; }
    bool isStance(int leg) const { return contact[leg]; }
    const Eigen::MatrixXd& getContactJac() const { return Jc; }          // 3*nc x 18
    const Eigen::MatrixXd& getContactJacDot() const { return dJc; }  // 3*nc x 18

    private:
    RobotStates* lowStates;
    EstimatorData* est;

    std::array<Leg<double>*, nLeg> legs;
    std::array<bool, nLeg> contact{};
    std::vector<int> stance;

    std::array<Eigen::MatrixXd, nLeg> JcLeg, dJcLeg;
    Eigen::MatrixXd Jc, dJc;
};

#endif
