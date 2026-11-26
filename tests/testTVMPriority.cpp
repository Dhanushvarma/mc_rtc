/*
 * Copyright 2015-2022 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/Robots.h>

#include <mc_solver/TVMQPSolver.h>

#include <mc_tasks/PostureTask.h>

#include <boost/test/unit_test.hpp>

#include "utils.h"

/** Task priority levels in the TVM backend: two posture tasks pull one joint to opposite targets. With the hierarchical
 * scheme the higher level wins outright; at one level the weighted scheme splits the difference; removing the winner at
 * runtime (the hierarchical scheme rebuilding its solver) lets the other reach its target. A third posture task holds
 * the other joints, below them in the hierarchy, beside them in the weighted scheme (TVM's weighted scheme throws on
 * levels above 1, which it means to scalarize) */

namespace
{

constexpr double target = 0.3; // [rad], NECK_Y's targets are +target and -target
constexpr size_t steps = 2000; // 10 s at 5 ms

struct Setup
{
  mc_rbdyn::RobotsPtr robots;
  std::unique_ptr<mc_solver::TVMQPSolver> solver;
  std::shared_ptr<mc_tasks::PostureTask> up, down, rest;

  Setup(bool hierarchical, int upLevel, int downLevel, int restLevel)
  {
    configureRobotLoader();
    auto rm = mc_rbdyn::RobotLoader::get_robot_module("JVRC1");
    robots = mc_rbdyn::loadRobot(*rm);
    solver = std::make_unique<mc_solver::TVMQPSolver>(robots, 0.005);
#ifdef TVM_USE_LEXLS
    if(hierarchical) { solver->useHierarchicalScheme(); }
#else
    BOOST_REQUIRE_MESSAGE(!hierarchical, "TVM was built without LexLS");
#endif
    auto make = [&](double t, int level, double weight)
    {
      auto task = std::make_shared<mc_tasks::PostureTask>(*solver, 0, 5.0, weight);
      task->selectActiveJoints(*solver, {"NECK_Y"});
      task->target({{"NECK_Y", {t}}});
      task->priority(level);
      return task;
    };
    up = make(target, upLevel, 1.0);
    down = make(-target, downLevel, 1.0);
    rest = std::make_shared<mc_tasks::PostureTask>(*solver, 0, 5.0, 1e-3);
    rest->selectUnactiveJoints(*solver, {"NECK_Y"});
    rest->priority(restLevel);
    solver->addTask(up);
    solver->addTask(down);
    solver->addTask(rest);
  }

  double neck() const { return robots->robot().q()[robots->robot().jointIndexByName("NECK_Y")][0]; }

  void run(size_t n)
  {
    for(size_t i = 0; i < n; ++i) { BOOST_REQUIRE(solver->run()); }
  }
};

} // namespace

#ifdef TVM_USE_LEXLS
BOOST_AUTO_TEST_CASE(TestTVMHierarchicalPriority)
{
  Setup s(true, 1, 2, 3);
  s.run(steps);
  BOOST_CHECK_SMALL(s.neck() - target, 1e-4);
  // Without the level-1 task, the hierarchical scheme rebuilds its solver and the level-2 task reaches its target
  s.solver->removeTask(s.up);
  s.run(steps);
  BOOST_CHECK_SMALL(s.neck() + target, 1e-4);
  // A task's level is fixed once it is in the solver
  BOOST_CHECK_THROW(s.down->priority(3), std::runtime_error);
}
#endif

BOOST_AUTO_TEST_CASE(TestTVMWeightedOneLevel)
{
  // Both at level 1 with equal weights: the weighted scheme splits the difference
  Setup s(false, 1, 1, 1);
  s.run(steps);
  BOOST_CHECK_SMALL(s.neck(), 1e-3);
}

BOOST_AUTO_TEST_CASE(TestTVMPriorityLevelZero)
{
  configureRobotLoader();
  auto rm = mc_rbdyn::RobotLoader::get_robot_module("JVRC1");
  auto robots = mc_rbdyn::loadRobot(*rm);
  mc_solver::TVMQPSolver solver(robots, 0.005);
  auto task = std::make_shared<mc_tasks::PostureTask>(solver, 0, 5.0, 1.0);
  BOOST_CHECK_THROW(task->priority(0), std::runtime_error);
}
