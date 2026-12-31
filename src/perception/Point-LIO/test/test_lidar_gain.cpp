// Exercise the actual ESKF measurement update, including its branch boundary.
#include "IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp"
#include <iostream>
template<int N> struct State {
  using scalar = double;
  enum { DOF=N, DIM=N };
  Eigen::Matrix<double,N,1> value=Eigen::Matrix<double,N,1>::Zero();
  void build_S2_state() {} void build_SO3_state() {}
  void build_vect_state() {} void build_SEN_state() {}
  void boxplus(const Eigen::Matrix<double,N,1>& dx) { value+=dx; }
};
Eigen::MatrixXd h; Eigen::VectorXd residual; double variance;
template<int N> void measurement(State<N>&,Eigen::Matrix3d,Eigen::Matrix3d,esekfom::dyn_share_modified<double>& d) {
  d.valid=true; d.h_x=h; d.z=residual; d.M_Noise=variance;
}
template<int N> int check() {
  using Filter=esekfom::esekf<State<N>,N>;
  Eigen::Matrix<double,N,N> p=Eigen::Matrix<double,N,N>::Identity();
  for(int i=0;i<N;++i) p(i,i)=.1+.03*i;
  for(int count : {N-1,N,N+1,60}) for(double r : {.01,.1,1.,10.}) {
    variance=r; h=Eigen::MatrixXd::Zero(count,12);residual.resize(count);
    for(int i=0;i<count;++i) {residual(i)=std::sin(.3*i);for(int j=0;j<12;++j) h(i,j)=std::cos(.13*i+.31*j)+((i%12)==j);}
    Eigen::MatrixXd full=Eigen::MatrixXd::Zero(count,N);full.leftCols(12)=h;
    Eigen::MatrixXd gain=p*full.transpose()*(full*p*full.transpose()+r*Eigen::MatrixXd::Identity(count,count)).inverse();
    Filter f;f.init_dyn_share_modified_2h(nullptr,nullptr,measurement<N>);f.change_P(p);
    if(!f.update_iterated_dyn_share_modified()) return 2;
    double state_error=(f.get_x().value-gain*residual).cwiseAbs().maxCoeff();
    double covariance_error=(f.get_P()-(p-gain*full*p)).cwiseAbs().maxCoeff();
    if(state_error>1e-8 || covariance_error>1e-8) {
      std::cerr<<"FAIL count="<<count<<" R="<<r<<" state="<<state_error<<" covariance="<<covariance_error<<"\n";return 1;
    }
  }
  return 0;
}

int main() {
  int result=check<24>(); if(result) return result;
  result=check<30>(); if(result) return result;
  std::cout<<"PASS: actual ESKF state/covariance, 32 branch/noise cases (n=24/30)\n";
}
