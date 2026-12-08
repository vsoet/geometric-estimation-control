#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>

namespace py = pybind11;
using V3 = Eigen::Vector3d;
using V9 = Eigen::Matrix<double,9,1>;
using M3 = Eigen::Matrix3d;
using M9 = Eigen::Matrix<double,9,9>;
using R3 = Eigen::Matrix<double,3,3,Eigen::RowMajor>;
using ND = py::array_t<double,py::array::c_style>;
constexpr double pi = 3.14159265358979323846;
constexpr double cut = pi-1e-8;

template<int R, int C> auto from(const py::handle& obj) {
    using Out=Eigen::Matrix<double,R,C>;
    constexpr int ndim=C==1 ? 1 : 2;
    if(!py::isinstance<ND>(obj)) throw std::invalid_argument("expected C-contiguous float64 array");
    auto a=py::reinterpret_borrow<ND>(obj);
    if(a.ndim()!=ndim || a.shape(0)!=R || (ndim==2 && a.shape(1)!=C))
        throw std::invalid_argument("unexpected input shape");
    if constexpr(C==1) return Out(Eigen::Map<const Out>(a.data()));
    else return Out(Eigen::Map<const Eigen::Matrix<double,R,C,Eigen::RowMajor>>(a.data()));
}

M3 hat(const V3& x) {
    M3 a;
    a<<0.,-x[2],x[1], x[2],0.,-x[0], -x[1],x[0],0.;
    return a;
}
M3 so_exp(const V3& v) {
    if(!v.allFinite()) throw std::invalid_argument("nonfinite rotation vector");
    const double angle=std::hypot(v.x(),v.y(),v.z()), u=angle*angle;
    if(!std::isfinite(angle)) throw std::invalid_argument("rotation-vector norm overflow");
    if(angle<=1e-3){
        const M3 k=hat(v);
        return M3::Identity()+(1+u*(-1./6+u/120.))*k+(.5+u*(-1./24+u/720.))*(k*k);
    }
    const M3 k=hat(v/angle);
    const double s=std::sin(.5*angle);
    return M3::Identity()+std::sin(angle)*k+2*s*s*(k*k);
}
M3 right(const V3& v) {
    const double t=v.norm(), u=t*t;
    const M3 k=hat(v);
    const double b=t<1e-3 ? .5+u*(-1./24+u/720.) : 2*std::pow(std::sin(t/2)/t,2);
    const double c=t<1e-3 ? 1./6+u*(-1./120+u/5040.) : (t-std::sin(t))/(t*u);
    return M3::Identity()-b*k+c*(k*k);
}
V3 so_log(const M3& r) {
    if(!r.allFinite() || r.cwiseAbs().maxCoeff()>1+1e-12 ||
       (r.transpose()*r-M3::Identity()).norm()>1e-12 || std::abs(r.determinant()-1)>1e-12)
        throw std::invalid_argument("log requires a proper rotation");
    const M3 k=.5*(r-r.transpose());
    const V3 v(k(2,1),k(0,2),k(1,0));
    const double sn=v.norm(), cs=(r.trace()-1)*.5, a=std::atan2(sn,cs);
    if(cs>=0){
        if(sn<=1e-3){double t=sn*sn;return (1+t*(1./6+3*t/40))*v;}
        return a/sn*v;
    }
    const M3 symmetric=.5*(r+r.transpose())-cs*M3::Identity();
    Eigen::Index ix;
    symmetric.diagonal().maxCoeff(&ix);
    V3 axis=symmetric.col(ix).normalized();
    if(sn<=8*std::numeric_limits<double>::epsilon()) return pi*axis;
    if(axis.dot(v)<0)axis=-axis;
    return a*axis;
}
struct EigenAudit {
    bool saved;
    EigenAudit() : saved(Eigen::internal::is_malloc_allowed()) {
        Eigen::internal::set_is_malloc_allowed(false);
    }
    ~EigenAudit(){Eigen::internal::set_is_malloc_allowed(saved);}
};
M9 covariance(const M9& x) {
    if(!x.allFinite()) throw std::runtime_error("nonfinite covariance");
    if(((x-x.transpose()).cwiseAbs().array() > (1e-13+1e-11*x.transpose().cwiseAbs().array())).any())
        throw std::runtime_error("asymmetric covariance");
    const M9 v=.5*(x+x.transpose());
    if(Eigen::LLT<M9>(v).info()!=Eigen::Success)
        throw std::runtime_error("covariance is not positive definite");
    return v;
}
class Mekf {
    M3 inertia_, inverse_, rate_density_, gyro_noise_, orient_noise_, bias_noise_;
    M3 r_;
    V3 w_, b_;
    M9 p_;
    V3 acceleration(const V3& w,const V3& torque) const {return inverse_*(torque-w.cross(inertia_*w));}
    M3 slope(const V3& w) const {return inverse_*(hat(inertia_*w)-hat(w)*inertia_);}
    V3 scale(const py::dict& conf, const char* key, bool pos) {
        V3 v=from<3,1>(conf[key]);
        if(!v.allFinite() || (v.array()<0).any() || (pos && (v.array()==0).any()))
            throw std::invalid_argument("invalid noise scale");
        return v;
    }
    void predict(const V3& torque,double dt,bool tick) {
        if(!torque.allFinite())throw std::invalid_argument("nonfinite torque input");
        const V3 v=w_+.5*dt*acceleration(w_,torque);
        const M3 dv=M3::Identity()+.5*dt*slope(w_);
        const V3 angle=dt*v, w=w_+dt*acceleration(v,torque);
        const M3 e=so_exp(angle);
        M9 f=M9::Identity(), q=M9::Zero();
        f.block<3,3>(0,0)=e.transpose();
        f.block<3,3>(0,3)=right(angle)*(dt*dv);
        f.block<3,3>(3,3)+=dt*slope(v)*dv;
        q.block<3,3>(0,0)=(dt*dt*dt/3)*rate_density_;
        q.block<3,3>(0,3)=.5*dt*dt*rate_density_;
        q.block<3,3>(3,0)=q.block<3,3>(0,3).transpose();
        q.block<3,3>(3,3)=dt*rate_density_;
        if(tick)q.block<3,3>(6,6)=bias_noise_;
        p_=covariance(f*p_*f.transpose()+q);
        r_=r_*e; w_=w;
    }
    template<int m>
    void update(const Eigen::Matrix<double,m,1>& v, const Eigen::Matrix<double,m,9>& h,
                const Eigen::Matrix<double,m,m>& noise) {
        using Mm=Eigen::Matrix<double,m,m>;
        const Eigen::Matrix<double,9,m> ph=p_*h.transpose();
        const Mm s=h*ph+noise;
        Eigen::LLT<Mm> solve(s);
        if(solve.info()!=Eigen::Success)throw std::runtime_error("invalid innovation covariance");
        const Eigen::Matrix<double,9,m> g=solve.solve(ph.transpose()).transpose();
        const V9 d=g*v;
        if(!d.allFinite()||d.head<3>().norm()>=cut)throw std::runtime_error("correction outside local chart");
        const M9 a=M9::Identity()-g*h;
        M9 reset=M9::Identity();
        reset.block<3,3>(0,0)=right(d.head<3>());
        p_=covariance(reset*(a*p_*a.transpose()+g*noise*g.transpose())*reset.transpose());
        r_=r_*so_exp(d.head<3>());
        w_+=d.segment<3>(3);
        b_+=d.tail<3>();
    }
public:
    explicit Mekf(const py::dict& cfg) {
        inertia_=from<3,3>(cfg["inertia_kg_m2"]);
        Eigen::LLT<M3> f(inertia_);
        if(!inertia_.allFinite()||!(inertia_.array()==inertia_.transpose().array()).all()||f.info()!=Eigen::Success)
            throw std::invalid_argument("inertia must be symmetric positive definite");
        inverse_=f.solve(M3::Identity());
        const double hold=py::cast<double>(cfg["torque_hold_s"]);
        if(!std::isfinite(hold)||hold<=0)throw std::invalid_argument("invalid torque hold");
        const M3 torque_cov=(scale(cfg,"torque_half_width_nm",false).array().square()/3.).matrix().asDiagonal();
        rate_density_=hold*inverse_*torque_cov*inverse_.transpose();
        gyro_noise_=scale(cfg,"gyro_std_rad_s",true).array().square().matrix().asDiagonal();
        orient_noise_=scale(cfg,"orientation_std_rad",true).array().square().matrix().asDiagonal();
        bias_noise_=scale(cfg,"bias_increment_std_rad_s",false).array().square().matrix().asDiagonal();
        r_=so_exp(from<3,1>(cfg["prior_rotation_vector_rad"]));
        w_=from<3,1>(cfg["prior_rate_rad_s"]);
        b_=from<3,1>(cfg["prior_bias_rad_s"]);
        const V9 sd=from<9,1>(cfg["prior_std"]);
        if(!w_.allFinite()||!b_.allFinite()||!sd.allFinite()||(sd.array()<=0).any())
            throw std::invalid_argument("invalid prior");
        p_=sd.array().square().matrix().asDiagonal();
        p_=covariance(p_);
    }
    // Offline replay API; each observation/torque buffer must be contiguous float64.
    void step(double dt,const py::object& torque,const py::object& gyro,const py::object& orient,bool tick) {
        if(!std::isfinite(dt)||dt<0)throw std::invalid_argument("invalid replay interval");
        const bool has_g=!gyro.is_none(),has_o=!orient.is_none();
        const V3 u=dt>0 ? from<3,1>(torque) : V3::Zero().eval();
        const V3 gy=has_g ? from<3,1>(gyro) : V3::Zero().eval();
        const M3 ob=has_o ? from<3,3>(orient) : M3::Identity().eval();
        if(!gy.allFinite())throw std::invalid_argument("nonfinite gyro");
        // No dynamic Eigen allocations allowed anywhere in prediction/update.
        const EigenAudit guard;
        if(dt>0)predict(u,dt,tick);
        V3 attitude;
        if(has_o){
            attitude=so_log(r_.transpose()*ob);
            if(attitude.norm()>=cut)throw std::runtime_error("orientation innovation reaches log cut");
        }
        if(has_g && has_o){
            Eigen::Matrix<double,6,1> v;
            v<<gy-w_-b_,attitude;
            Eigen::Matrix<double,6,9> h=Eigen::Matrix<double,6,9>::Zero();
            h.block<3,3>(0,3).setIdentity();h.block<3,3>(0,6).setIdentity();h.block<3,3>(3,0).setIdentity();
            Eigen::Matrix<double,6,6> n=Eigen::Matrix<double,6,6>::Zero();
            n.block<3,3>(0,0)=gyro_noise_;n.block<3,3>(3,3)=orient_noise_;
            update<6>(v,h,n);
        }else if(has_g || has_o){
            Eigen::Matrix<double,3,9> h=Eigen::Matrix<double,3,9>::Zero();
            if(has_g){
                h.block<3,3>(0,3).setIdentity();h.block<3,3>(0,6).setIdentity();
                update<3>(gy-w_-b_,h,gyro_noise_);
            }else{
                h.block<3,3>(0,0).setIdentity();
                update<3>(attitude,h,orient_noise_);
            }
        }
    }
    py::tuple snapshot() const {return py::make_tuple(r_,w_,b_,p_);}
};

PYBIND11_MODULE(gse_native,_m){
    _m.doc()="Offline Eigen/C++17 MEKF parity and timing prototype";
    _m.def("exp_so3",&so_exp);
    _m.def("log_so3",&so_log);
    _m.def("right_jacobian",&right);
    py::class_<Mekf>(_m,"Mekf").def(py::init<const py::dict&>())
      .def("step",&Mekf::step).def("snapshot",&Mekf::snapshot);
}
