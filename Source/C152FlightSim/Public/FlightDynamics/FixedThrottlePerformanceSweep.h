#pragma once 

#include "FlightDynamics/FixedThrottleFlightPathSolver.h"

#include <vector>

namespace C152::FlightDynamics
{
	struct FFixedThrottleSweepRequest
	{
		FFixedThrottleFlightPathRequest
			FirstPointRequest{};

		double MaximumTrueAirspeedMetersPerSecond = 0.0;

		double TrueAirspeedIncrementMetersPerSecond = 0.0;

		FFixedThrottleFlightPathSolverSettings
			SolverSettings{};

		[[nodiscard]]
		bool IsValid() const;
	};

	struct FFixedThrottleSweepPoint
	{
		double TrueAirspeedMetersPerSecond = 0.0;
		bool bSolutionConverged = false;

		FSteadyFlightTrimResult Result{};
	};

	struct FFixedThrottleSweepResult
	{
		std::vector<FFixedThrottleSweepPoint>
			Points{};

		int ConvergedPointCount = 0;
	};

	class FFixedThrottlePerformanceSweep final
	{
	public:

		[[nodiscard]]
		static bool TryEvaluate(
			const FAerodynamicModelConfiguration&
				AerodynamicConfiguration,
			const FPropulsionModelConfiguration&
				PropulsionConfiguration,
			const FAircraftMassProperties& MassProperties,
			const FAtmosphereState& Atmosphere,
			const FFixedThrottleSweepRequest& Request,
			FFixedThrottleSweepResult& OutResult);
	};
}