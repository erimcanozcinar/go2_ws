#ifndef LEVEL_HPP
#define LEVEL_HPP

#include <string>
#include "Eigen/Dense"

// HQP'nin bir öncelik seviyesi (sadece veri):
//     A x = b              (eşitlik,   ||A x - b||^2 minimize edilir)
//     lb <= D x <= ub      (eşitsizlik, slack ile gevşetilebilir)
// A veya D 0 satırlı olabilir. Tek yönlü satırlar için ±qpOASES::INFTY kullanılabilir.
//
// Görevlerden Level üretme ve birleştirme operatörleri (operator+, operator*) Task.hpp'dedir.
struct Level {
    Eigen::MatrixXd A;
    Eigen::VectorXd b;
    Eigen::MatrixXd D;
    Eigen::VectorXd lb, ub;
    std::string name;
};

#endif
