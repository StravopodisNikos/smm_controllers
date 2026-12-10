// Offline test of the actual SMM dynamics adapter. No ROS node or motor commands.
// Link against the existing target containing smm_dynamics_adapter.cpp.
#include "smm_controllers/core/smm_dynamics_adapter.hpp"
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
using Eigen::MatrixXd;
using Eigen::VectorXd;
using smm_controllers::SmmDynamicsAdapter;
struct Joint { MatrixXd M,C; VectorXd G; };
struct Op { MatrixXd M,J,dJ; VectorXd C,G; };
Joint joint(SmmDynamicsAdapter& a,const VectorXd& q,const VectorXd& v) {
  Joint r;
  if (!a.computeJointDynamics(q,v,r.M,r.C,r.G) ||
      !r.M.allFinite() || !r.C.allFinite() || !r.G.allFinite())
    throw std::runtime_error("computeJointDynamics failed or returned nonfinite data");
  return r;
}
Op op(SmmDynamicsAdapter& a,const VectorXd& q,const VectorXd& v) {
  Op r;
  if (!a.computeNonredundantOperationalDynamics(q,v,r.M,r.C,r.G,r.J,r.dJ) ||
      !r.M.allFinite() || !r.C.allFinite() || !r.G.allFinite() ||
      !r.J.allFinite() || !r.dJ.allFinite())
    throw std::runtime_error("computeNonredundantOperationalDynamics failed or returned nonfinite data");
  return r;
}
struct FD { MatrixXd Mdot,C; };
FD christoffel(SmmDynamicsAdapter& a,const VectorXd& q,const VectorXd& v,double h) {
  const int n=q.size(); const VectorXd z=VectorXd::Zero(n);
  std::vector<MatrixXd> d(n);
  FD r{MatrixXd::Zero(n,n),MatrixXd::Zero(n,n)};
  for(int k=0;k<n;++k){
    VectorXd qp=q,qm=q; qp(k)+=h; qm(k)-=h;
    d[k]=(joint(a,qp,z).M-joint(a,qm,z).M)/(2*h);
    r.Mdot+=v(k)*d[k];
  }
  for(int i=0;i<n;++i) for(int j=0;j<n;++j) for(int k=0;k<n;++k)
    r.C(i,j)+=0.5*(d[k](i,j)+d[j](i,k)-d[i](j,k))*v(k);
  return r;
}
int main(int argc,char** argv) {
  if(argc!=2){std::cerr<<"Usage: smm_dynamics_validation <synthesis_yaml_directory>\n";return 2;}
  try {
    SmmDynamicsAdapter b,s;
    if(!b.initialize(argv[1],"body","exact",0.05)||!s.initialize(argv[1],"spatial","exact",0.05))
      throw std::runtime_error("adapter initialization failed");
    const int n=b.dof();
    if(n!=3||s.dof()!=n) throw std::runtime_error("This test uses the current 3-DoF anatomy; adapt the sample states for other DOFs.");
    const VectorXd z=VectorXd::Zero(n);
    std::vector<VectorXd> qs{z,(VectorXd(n)<<.2,-.3,.4).finished(),(VectorXd(n)<<-.3,.2,-.1).finished()};
    std::vector<VectorXd> vs{(VectorXd(n)<<.2,-.3,.4).finished(),(VectorXd(n)<<.4,.2,-.3).finished(),(VectorXd(n)<<.5,-.4,.3).finished()};
    int failures=0;
    std::cout<<std::scientific<<std::setprecision(7);
    auto check=[&](const std::string& label,double error,double tolerance){
      bool pass=std::isfinite(error)&&error<=tolerance;
      std::cout<<(pass?"PASS ":"FAIL ")<<label<<": "<<error<<" (tol "<<tolerance<<")\n";
      if(!pass)++failures;
    };
    // Provisional tolerances for the library's float calculations and central differences.
    const double h=1e-3;
    for(size_t t=0;t<qs.size();++t){
      const auto& q=qs[t];const auto& v=vs[t];
      std::cout<<"\n=== State "<<t<<" q="<<q.transpose()<<" dq="<<v.transpose()<<" ===\n";
      const Joint B=joint(b,q,v), S=joint(s,q,v);
      std::cout<<"M_body:\n"<<B.M<<"\nM_spatial:\n"<<S.M<<"\n";
      for(const auto* R:{&B,&S}){
        check("mass symmetry",(R->M-R->M.transpose()).norm(),1e-5);
        Eigen::SelfAdjointEigenSolver<MatrixXd> eig(0.5*(R->M+R->M.transpose()));
        if(eig.info()!=Eigen::Success)throw std::runtime_error("eigensolver failed");
        double mn=eig.eigenvalues().minCoeff();std::cout<<"min eig M="<<mn<<"\n";
        if(!(mn>0.0))++failures;
      }
      check("M_body - M_spatial",(B.M-S.M).norm(),1e-5+1e-3*B.M.norm());
      check("G_body - G_spatial",(B.G-S.G).norm(),1e-4+1e-3*B.G.norm());
      const FD FB=christoffel(b,q,v,h), FS=christoffel(s,q,v,h);
      const FD FB2=christoffel(b,q,v,h/2), FS2=christoffel(s,q,v,h/2);
      const VectorXd cb=B.C*v, cs=S.C*v, rb=FB.C*v, rs=FS.C*v;
      std::cout<<"C_body*dq: "<<cb.transpose()<<"\nC_spatial*dq: "<<cs.transpose()<<"\nC_FD_body*dq: "<<rb.transpose()<<"\nC_FD_spatial*dq: "<<rs.transpose()<<"\n";
      check("FD step sensitivity body",((FB.C-FB2.C)*v).norm(),2e-4);
      check("FD step sensitivity spatial",((FS.C-FS2.C)*v).norm(),2e-4);
      check("body Coriolis torque vs FD",(cb-rb).norm(),1e-4+0.01*rb.norm());
      check("spatial Coriolis torque vs FD",(cs-rs).norm(),1e-4+0.01*rs.norm());
      check("body vs spatial Coriolis torque",(cb-cs).norm(),1e-4+0.01*rb.norm());
      check("body scalar energy identity",std::abs(v.dot(FB.Mdot*v-2*cb)),2e-4);
      check("spatial scalar energy identity",std::abs(v.dot(FS.Mdot*v-2*cs)),2e-4);
      check("body C(q,0)",joint(b,q,z).C.norm(),1e-6);
      check("spatial C(q,0)",joint(s,q,z).C.norm(),1e-6);
      const Op O=op(b,q,v), P=op(b,q+h*v,z), N=op(b,q-h*v,z);
      const MatrixXd dJfd=(P.J-N.J)/(2*h);
      std::cout<<"dJ*dq analytical: "<<(O.dJ*v).transpose()<<"\ndJ*dq FD: "<<(dJfd*v).transpose()<<"\n";
      check("operational dJ*dq vs FD",((O.dJ-dJfd)*v).norm(),1e-4+0.01*(dJfd*v).norm());
      check("exact operational mass reconstruction",(O.J.transpose()*O.M*O.J-B.M).norm(),1e-4+1e-3*B.M.norm());
      check("exact operational gravity reconstruction",(O.J.transpose()*O.G-B.G).norm(),1e-4+1e-3*B.G.norm());
      check("exact operational Coriolis reconstruction using FD dJ",(O.J.transpose()*(O.C+O.M*dJfd*v)-cb).norm(),2e-4+0.01*cb.norm());
    }
    std::cout<<"\nTOTAL FAILED CHECKS: "<<failures<<"\n";
    return failures?1:0;
  }catch(const std::exception& e){std::cerr<<"Validation error: "<<e.what()<<"\n";return 2;}
}
