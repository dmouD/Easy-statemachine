#include "easy_sm_examples/patrol_machine.hpp"

// 独立有限自检入口，执行全链路状态机与 Nav2 集成自检后退出
int main(int argc, char** argv) {
  return easy_sm::examples::runPatrolSelfCheck(argc, argv);
}
