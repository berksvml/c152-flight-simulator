#pragma once

#include "FlightDynamics/SteadyFlightTrimSolver.h"

#include <vector>

namespace C152::FlightDynamics
{
	struct FSteadyFlightSweepRequest
	{
		FSteadyFlightTrimRequest FirstPointTrimRequest{};

		double MaximumTrueAirspeedMetersPerSecond = 0.0;
		double TrueAirspeedIncrementMetersPerSecond = 0.0;

		FSteadyFlightTrimSolverSettings SolverSettings{};

		[[nodiscard]]
		bool IsValid() const;
	};

	struct FSteadyFlightSweepPoint
	{
		double TrueAirspeedMetersPerSecond = 0.0;
		bool bTrimConverged = false;

		FSteadyFlightTrimResult TrimResult{};
	};

	struct FSteadyFlightSweepResult
	{
		std::vector<FSteadyFlightSweepPoint> Points{};
		int ConvergedPointCount = 0;
	};

	class FSteadyFlightPerformanceSweep final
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
			const FSteadyFlightSweepRequest& Request,
			FSteadyFlightSweepResult& OutResult);
	};
}