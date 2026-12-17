#ifndef CONTACT_TASK_HPP
#define CONTACT_TASK_HPP

#include "legged_controllers/WBC/TaskSet/Task.hpp"
#include "legged_controllers/WBC/TaskSet/ContactModel.hpp"

// Temas kısıtı, bacak başına 3 satır (toplam 12, sabit):
//     yerdeki ayak hareket etmez (Bellicoso 2016, denklem 3 ve 16):  J_i du = -J̇_i u
//     havadaki ayağın temas kuvveti sıfırdır:                        f_i = 0
// DynamicsTask ile aynı seviyede olmalıdır.
class ContactTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nF = 12;             // temas kuvvetleri: 4 bacak x 3 (RF, LF, RH, LH), dünya çerçevesi
        static constexpr int nVar = nu + nTau + nF; // x = [du(18); tau(12); f(12)]

        explicit ContactTask(ContactModel* _contacts);
        ~ContactTask() = default;

    protected:
        void calcTaskEquality() override;

    private:
        ContactModel* contacts;
};

#endif
