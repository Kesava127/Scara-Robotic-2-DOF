#include "kinematics.hpp"
#include <cstdio>
#include <cstdlib>

int main() {
    using namespace scara;
    int checked=0;
    for(int x=-100;x<=200;x+=5) for(int y=5;y<=195;y+=5) {
        Vec p{double(x),double(y)}, recovered;
        std::array<double,2> angles;
        if(!inverse(p,angles)) continue;
        for(int i=0;i<2;i++) {
            if(std::abs(norm(p-elbow(i,angles[i]))-link)>1e-6) {
                std::fprintf(stderr,"Distal link error at %d,%d\n",x,y);
                return EXIT_FAILURE;
            }
        }
        if(!forward(angles,p,recovered)||norm(recovered-p)>1e-5) {
            std::fprintf(stderr,"Forward kinematics error at %d,%d\n",x,y);
            return EXIT_FAILURE;
        }
        checked++;
    }
    std::array<double,2> angles;
    if(inverse({500,500},angles)||!inverse({50,100},angles)||checked==0)
        return EXIT_FAILURE;
    std::printf("Passed: %d reachable grid points, home and unreachable target.\n",checked);
    return EXIT_SUCCESS;
}
