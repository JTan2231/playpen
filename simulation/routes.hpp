#pragma once

#include "../environments/maps.hpp"
#include "../robots/control.hpp"

namespace simulation {

constexpr double startLine = 1.45;
sim::Vec3 course(double distance);

inline const sim::Vec3 roverStart = course(startLine) +
    sim::Vec3{robots::Rover::axle, 0, robots::Rover::rideHeight};
constexpr sim::Vec3 quadStart{environments::pad.x, environments::pad.y, robots::Quadcopter::halfHeight};
constexpr sim::Vec3 roomStart{environments::roomPad.x, environments::roomPad.y, robots::Quadcopter::halfHeight};

inline const robots::DrivePlan laps{
    roverStart, {environments::centerDash,{},environments::bend,environments::straight/2},
    course, startLine, 2*environments::lap, robots::ticksAt(650)};
std::optional<robots::Target> courseFlight(double t);
std::optional<robots::Target> apartmentTour(double t);
inline const robots::FlightPlan flyCourse{
    quadStart, {environments::padMark,environments::pad,environments::markRadius}, courseFlight};
inline const robots::FlightPlan survey{
    robots::localStart, {environments::padMark,{},environments::markRadius}, robots::surveyFlight};

} // namespace simulation
