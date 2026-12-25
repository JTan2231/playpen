#pragma once

#include "maps.hpp"
#include "../robots/control.hpp"

namespace demo {

constexpr double startLine = 1.45;
sim::Vec3 course(double distance);

inline const sim::Vec3 roverStart = course(startLine) +
    sim::Vec3{robots::Rover::axle, 0, robots::Rover::rideHeight};
constexpr sim::Vec3 quadStart{pad.x, pad.y, robots::Quadcopter::halfHeight};
constexpr sim::Vec3 roomStart{roomPad.x, roomPad.y, robots::Quadcopter::halfHeight};

inline const robots::DrivePlan laps{roverStart, {centerDash,{},bend,straight/2},
                                    course, startLine, 2*lap, robots::ticksAt(650)};
std::optional<robots::Target> courseFlight(double t);
std::optional<robots::Target> roomCircuit(double t);
std::optional<robots::Target> apartmentTour(double t);
inline const robots::FlightPlan flyCourse{quadStart, {padMark,pad,markRadius}, courseFlight};
inline const robots::FlightPlan survey{robots::localStart, {padMark,{},markRadius}, roomCircuit, indoorSurfaces};

} // namespace demo
