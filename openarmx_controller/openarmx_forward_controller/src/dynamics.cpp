#include "openarmx_forward_controller/dynamics.hpp"
#include <openarmx_control_core/dynamics.hpp>
namespace openarmx_forward_controller {
struct Dynamics::Impl {openarmx_control_core::Dynamics dynamics;};
Dynamics::Dynamics():impl_(std::make_unique<Impl>()){}
Dynamics::~Dynamics()=default;
void Dynamics::configure(const std::string&xml,const std::vector<std::string>&joints,const std::array<double,3>&g){impl_->dynamics.configure(xml,joints,g);}
void Dynamics::gravity(const std::array<double,3>&g){impl_->dynamics.gravity(g);}
Values Dynamics::compute(const Values&q,const Values&v,const Values&a){return impl_->dynamics.compute(q,v,a);}
const Values&Dynamics::lower()const{return impl_->dynamics.lower();}
const Values&Dynamics::upper()const{return impl_->dynamics.upper();}
}
