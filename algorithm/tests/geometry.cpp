#include "../lamp.hpp"
#include <iostream>
#include <cassert>
#include <array>
#include <cmath>
constexpr int W=526,H=266,Str=3*W+6;
std::vector<unsigned char> pix(H*Str,199);
lamp::Frame f{pix.data(),W,H,Str};
void sample(double x0,double y0,double R,int color,int n,double t){
    for(int y=0;y<H;y++) for(int x=0;x<W;x++){
        double dx=(x-x0)/R,dy=(y-y0)/R;
        if(dx*dx+dy*dy>1.0) continue;
        auto*p=pix.data()+Str*y+3*x;
        p[0]=30;p[1]=26;p[2]=24;
        double u=dx*std::cos(t)+dy*std::sin(t),v=dy*std::cos(t)-dx*std::sin(t);
        if((n>0&&std::abs(v)<0.096&&std::abs(std::abs(u)-.46)<.165&&(n>=2||u>=0))||
           (n>2&&std::abs(u)<0.096&&std::abs(std::abs(v)-.46)<.165&&(n>=4||v>=0))){
            p[0]=color==1?249:11;p[1]=color==1?160:58;p[2]=color==1?3:250;
        }
    }
}
int main(){
  int ok=0,total=0,errors=0;
  for (int n=0;n<=4;n++) for(int c=1;c<=2;c++) for (double rad: {20.,40.,58.})for(int angle=0; angle<180;angle+=6){
      std::fill(pix.begin(),pix.end(),197);
      sample(245,132,rad,c,n,angle*0.01745329252);
      auto b=lamp::detect(f);
      total++;
      if ((n==2||n==4)?(b.size()==1&&b[0].count==n&&b[0].color==c):b.empty())ok++;
      else if(++errors<10) std::cerr<<n<<" lights, color "<<c<<" rad "<<rad<<" angle "<<angle<<" : "<<b.size()<<" detections\n";
  }
  std::cout<<ok<<" / "<<total<<" synthetic cases passed"<<std::endl;
  std::fill(pix.begin(),pix.end(),197);
  sample(173,122,40,1,4,.42);
  sample(306,149,44,1,2,1.51);
  sample(487,8,37,1,4,.64);
  auto b=lamp::detect(f);
  std::cout<<"Two complete and one clipped plate: ";for(auto p:b)std::cout<<p.name()<<" "<<p.count<<" "; std::cout<<"\n";
  assert(b.size()==2 && b[0].count+b[1].count==6);
  return errors!=0;
}
