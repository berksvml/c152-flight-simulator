#pragma once

#include "FlightDynamics/SteadyFlightTrimSolver.h"

namespace C152::FlightDynamics
{
	struct FFixedThrottleFlightPathRequest
	{
		double TrueAirspeedMetersPerSecond = 0.0;
		double FixedThrottle = 0.0;

		double GravityAccelerationMetersPerSecondSquared =
			9.80665;

		double MinimumAngleOfAttackRadians =
			DegreesToRadians(-10.0);

		double MaximumAngleOfAttackRadians =
			DegreesToRadians(18.0);

		double MinimumElevatorRadians =
			DegreesToRadians(-18.0);

		double MaximumElevatorRadians =
			DegreesToRadians(25.0);

		double MinimumFlightPathAngleRadians =
			DegreesToRadians(-30.0);

		double MaximumFlightPathAngleRadians =
			DegreesToRadians(30.0);

		double InitialAngleOfAttackRadians =
			DegreesToRadians(4.0);

		[[nodiscard]]
		bool IsValid() const;
	};

	struct FFixedThrottleFlightPathSolverSettings
	{
		int BracketScanIntervalCount = 200;
		int MaximumBisectionIterations = 80;

		double NormalizedForceTolerance =
			1.0e-10;

		[[nodiscard]]
		bool IsValid() const;
	};

	class FFixedThrottleFlightPathSolver final
	{
	public:
		// Solves steady symmetric flight for angle of attack,
		// elevator and flight-path angle at a fixed throttle.
		// On failure, OutResult is not modified.
		[[nodiscard]]
		static bool TrySolve(
			const FAerodynamicModelConfiguration&
			AerodynamicConfiguration,
			const FPropulsionModelConfiguration&
			PropulsionConfiguration,
			const FAircraftMassProperties& MassProperties,
			const FAtmosphereState& Atmosphere,
			const FFixedThrottleFlightPathRequest& Request,
			FSteadyFlightTrimResult& OutResult);

		[[nodiscard]]
		static bool TrySolve(
			const FAerodynamicModelConfiguration&
			AerodynamicConfiguration,
			const FPropulsionModelConfiguration&
			PropulsionConfiguration,
			const FAircraftMassProperties& MassProperties,
			const FAtmosphereState& Atmosphere,
			const FFixedThrottleFlightPathRequest& Request,
			const FFixedThrottleFlightPathSolverSettings&
			Settings,
			FSteadyFlightTrimResult& OutResult);
	};
}