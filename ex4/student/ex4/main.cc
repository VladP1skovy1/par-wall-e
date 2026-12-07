/*
 * File name: main.cc
 * Date:      2018/10/02 23:52
 * Author:    Miroslav Kulich
 */

#include <cstdlib>
#include <iostream>
#include <gtkmm/application.h>
#include <gtkmm/window.h>
#include <thread>

#include "map_grid.h"
#include "canvas.h"
#include "window.h"

#include "control.h"
#include "exploration.h"
#include "task_state.h"

namespace {

imr::CPoint parseGoal(int argc, char **argv, imr::CMapGrid &grid) {
  imr::CPoint goal(imr::DEFAULT_GOAL_X, imr::DEFAULT_GOAL_Y);
  if (argc >= 3) {
    char *endX = nullptr;
    char *endY = nullptr;
    const double parsedX = std::strtod(argv[1], &endX);
    const double parsedY = std::strtod(argv[2], &endY);
    if (endX != argv[1] && *endX == '\0' && endY != argv[2] && *endY == '\0') {
      if (grid.isInside(grid.worldToCellX(parsedX), grid.worldToCellY(parsedY))) {
        goal = imr::CPoint(parsedX, parsedY);
      } else {
        std::cerr << "Goal [" << parsedX << ", " << parsedY
                  << "] is outside the map, using default ["
                  << goal.x << ", " << goal.y << "]." << std::endl;
      }
    } else {
      std::cerr << "Invalid goal arguments, using default ["
                << goal.x << ", " << goal.y << "]." << std::endl;
    }
  }
  return goal;
}

} // namespace

int main(int argc, char **argv) {
  auto app = Gtk::Application::create("cz.cvut.ciirc.imr.par.ex4");

  imr::CWindow win;
  imr::CCanvas &canvas = imr::CCanvas::getInstance();

  win.set_title("PAR - Ex4 Object Manipulation");
  win.set_default_size(600, 600);
  win.add(canvas);
  canvas.show();

  imr::CMapGrid grid(200, 200, 0.05, -5.0, -5.0);
  const imr::CPoint goal = parseGoal(argc, argv, grid);
  std::cout << "Target goal: [" << goal.x << ", " << goal.y << "]" << std::endl;

  imr::CControl control(grid, goal);
  imr::CExploration explorer(grid, control);

  std::thread t1(&imr::CControl::main, &control);
  std::thread t2(&imr::CExploration::main, &explorer);
  app->run(win);
  control.stop();
  explorer.stop();
  t1.join();
  t2.join();

  return 0;
}
