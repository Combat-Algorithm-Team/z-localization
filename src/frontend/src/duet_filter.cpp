#include "zlio/duet_filter.hpp"
#include <Eigen/Cholesky>
#include <Eigen/LU>
namespace zlio {
namespace {
Mat3 rightJacobian(const Vec3& v) {
    const double a=v.norm(); const Mat3 W=skew(v);
    if(a<1e-6) return Mat3::Identity()-.5*W+W*W/6.;
    return Mat3::Identity()-(1-std::cos(a))/(a*a)*W+(a-std::sin(a))/(a*a*a)*W*W;
}
Mat21 inverseSPD(const Mat21& p) {
    if(!p.allFinite() || (p.diagonal().array()<=0).any()) throw NumericalError("duet nonpositive covariance");
    const Vec21 s=p.diagonal().cwiseSqrt().cwiseInverse();
    const Mat21 n=s.asDiagonal()*p*s.asDiagonal();
    Eigen::LDLT<Mat21> f(n);
    if(!n.isApprox(n.transpose(),1e-9) || f.info()!=Eigen::Success ||
       f.vectorD().minCoeff()<=21*std::numeric_limits<double>::epsilon()*f.vectorD().maxCoeff())
        throw NumericalError("duet covariance lost positive definiteness");
    const Mat21 out=s.asDiagonal()*f.solve(s.asDiagonal().toDenseMatrix());
    return .5*(out+out.transpose()).eval();
}
}
JointState jointRetract(const JointState& x,const Vec21& d) {
    JointState y{x}; y.navigation=retract(x.navigation,d.head<15>());
    y.primary_from_secondary.rotation=(x.primary_from_secondary.rotation*expRotation(d.segment<3>(15))).normalized();
    y.primary_from_secondary.position+=d.tail<3>(); return y;
}
Vec21 jointDifference(const JointState& x,const JointState& ref) {
    Vec21 d; d.head<15>()=difference(x.navigation,ref.navigation);
    d.segment<3>(15)=logRotation(ref.primary_from_secondary.rotation.conjugate()*x.primary_from_secondary.rotation);
    d.tail<3>()=x.primary_from_secondary.position-ref.primary_from_secondary.position; return d;
}
Mat21 jointReset(const Vec21& d) {
    Mat21 J=Mat21::Identity(); J.topLeftCorner<15,15>()=errorResetJacobian(d.head<15>());
    J.block<3,3>(15,15)=rightJacobian(d.segment<3>(15)); return J;
}
void JointFilter::reset(const State& x,const Mat15& p) {
    navigation_.reset(x,p); extrinsic_=config_.primary_from_secondary;
    covariance_.setZero(); covariance_.topLeftCorner<15,15>()=p;
    covariance_.block<3,3>(15,15).diagonal().setConstant(config_.rotation_std*config_.rotation_std);
    covariance_.bottomRightCorner<3,3>().diagonal().setConstant(config_.translation_std*config_.translation_std);
}
ImuSegment JointFilter::predict(const Imu& left,const Imu& right,const Vec3& gravity,const ImuNoise& noise) {
    const double dt=seconds(right.time-left.time);
    const Imu midpoint=interpolateImu(left,right,left.time+(right.time-left.time)/2);
    const Mat15 F=Mat15::Identity()+dt*dynamicsJacobian(state(),midpoint,gravity);
    auto segment=navigation_.predict(left,right,gravity,noise);
    if(config_.enabled && !config_.fixed_lag) {
        const Eigen::Matrix<double,15,6> cross=F*covariance_.topRightCorner<15,6>();
        covariance_.topLeftCorner<15,15>()=navigation_.covariance();
        covariance_.topRightCorner<15,6>()=cross; covariance_.bottomLeftCorner<6,15>()=cross.transpose();
        // Rigid calibration is constant: Q_ext=0; cross covariance is retained.
    }
    return segment;
}
UpdateResult JointFilter::updateJoint(const std::function<JointObservation(const JointState&,const Mat21&)>& fn,
                                      int iterations,double tolerance) {
    const JointState prior{state(),extrinsic_}; const Mat21 P=covariance_, info=inverseSPD(P);
    JointState current=prior;
    for(int k=0;k<iterations;++k) {
        const Vec21 e=jointDifference(current,prior);
        const Mat21 reset=jointReset(e), J=reset.inverse();
        const Mat21 chart=reset*P*reset.transpose();
        const auto obs=fn(current,chart);
        if(obs.count[0]+obs.count[1]==0) return {};
        const Mat21 posterior=inverseSPD(J.transpose()*info*J+obs.information);
        const Vec21 d=-posterior*(J.transpose()*info*e+obs.gradient);
        if(!d.allFinite()) throw NumericalError("duet nonfinite update");
        const JointState next=jointRetract(current,d);
        const bool small=(next.navigation.pose.position-current.navigation.pose.position).norm()<tolerance &&
            d.segment<3>(3).norm()<tolerance && d.tail<6>().norm()<tolerance &&
            (next.navigation.velocity-current.navigation.velocity).norm()<tolerance &&
            (next.navigation.gyro_bias-current.navigation.gyro_bias).norm()<tolerance &&
            (next.navigation.accel_bias-current.navigation.accel_bias).norm()<tolerance;
        if(k+1==iterations || small) {
            const Mat21 G=jointReset(d);
            const Mat21 updated=G*posterior*G.transpose();
            covariance_=.5*(updated+updated.transpose()).eval();
            (void)inverseSPD(covariance_);
            extrinsic_=next.primary_from_secondary;
            navigation_.reset(next.navigation,covariance_.topLeftCorner<15,15>());
            return {true};
        }
        current=next;
    }
    return {};
}
}
