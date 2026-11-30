#include "FlightDynamics/SteadyFlightPerformanceSweep.h"

#include <cmath>
#include <utility>

namespace SteadyFlightPerformanceSweepInternal
{
	constexpr double MinimumPositiveValue = 1.0e-12;
	constexpr double IntervalCountTolerance = 1.0e-9;
	constexpr double MaximumIntervalCount = 1000.0;

	bool IsAtmosphereValid(
		const C152::FlightDynamics::FAtmosphereState& Atmosphere)
	{
		return std::isfinite(Atmosphere.TemperatureKelvin)
			&& std::isfinite(Atmosphere.PressurePascals)
			&& std::isfinite(Atmosphere.DensityKilogramsPerCubicMeter)
			&& std::isfinite(Atmosphere.SpeedOfSoundMetersPerSecond)
			&& Atmosphere.TemperatureKelvin > MinimumPositiveValue
			&& Atmosphere.DensityKilogramsPerCubicMeter > MinimumPositiveValue
			&& Atmosphere.SpeedOfSoundMetersPerSecond > MinimumPositiveValue;
	}
}

namespace C152::FlightDynamics
{
	bool FSteadyFlightSweepRequest::IsValid() const
	{
		if (!FirstPointTrimRequest.IsValid()
			|| !SolverSettings.IsValid()
			|| !std::isfinite(MaximumTrueAirspeedMetersPerSecond)
			|| !std::isfinite(TrueAirspeedIncrementMetersPerSecond))
		{
			return false;
		}

		if (MaximumTrueAirspeedMetersPerSecond
			< FirstPointTrimRequest.TrueAirspeedMetersPerSecond
			|| TrueAirspeedIncrementMetersPerSecond
			<= SteadyFlightPerformanceSweepInternal::MinimumPositiveValue)

		{
			return false;
		}
		const double RawIntervalCount =
			(MaximumTrueAirspeedMetersPerSecond
				- FirstPointTrimRequest
				.TrueAirspeedMetersPerSecond)
			/ TrueAirspeedIncrementMetersPerSecond;

		if (!std::isfinite(RawIntervalCount)
			|| RawIntervalCount
			> SteadyFlightPerformanceSweepInternal::
			MaximumIntervalCount)
		{
			return false;
		}

		const double RoundedIntervalCount =
			std::round(RawIntervalCount);

		return std::abs(
			RawIntervalCount
			- RoundedIntervalCount)
			<= SteadyFlightPerformanceSweepInternal::
			IntervalCountTolerance;
	}

	bool FSteadyFlightPerformanceSweep::TryEvaluate(
		const FAerodynamicModelConfiguration&
		AerodynamicConfiguration,
		const FPropulsionModelConfiguration&
		PropulsionConfiguration,
		const FAircraftMassProperties& MassProperties,
		const FAtmosphereState& Atmosphere,
		const FSteadyFlightSweepRequest& Request,
		FSteadyFlightSweepResult& OutResult)
	{
		if (!AerodynamicConfiguration.IsValid()
			|| !PropulsionConfiguration.IsValid()
			|| !MassProperties.IsValid()
			|| !SteadyFlightPerformanceSweepInternal::
			IsAtmosphereValid(Atmosphere)
			|| !Request.IsValid())
		{
			return false;
		}

		const double RawIntervalCount =
			(Request.MaximumTrueAirspeedMetersPerSecond
				- Request.FirstPointTrimRequest
				.TrueAirspeedMetersPerSecond)
			/ Request.TrueAirspeedIncrementMetersPerSecond;

		const int IntervalCount =
			static_cast<int>(
				std::llround(RawIntervalCount));

		FSteadyFlightSweepResult CandidateResult{};

		CandidateResult.Points.reserve(
			IntervalCount + 1);

		FSteadyFlightTrimRequest TrimRequest =
			Request.FirstPointTrimRequest;

		for (int PointIndex = 0;
			PointIndex <= IntervalCount;
			++PointIndex)
		{
			const double TrueAirspeedMetersPerSecond =
				PointIndex == IntervalCount
				? Request
				.MaximumTrueAirspeedMetersPerSecond
				: Request.FirstPointTrimRequest
				.TrueAirspeedMetersPerSecond
				+ PointIndex
				* Request
				.TrueAirspeedIncrementMetersPerSecond;

			TrimRequest.TrueAirspeedMetersPerSecond =
				TrueAirspeedMetersPerSecond;

			FSteadyFlightTrimResult TrimResult{};

			const bool bTrimConverged =
				FSteadyFlightTrimSolver::TrySolve(
					AerodynamicConfiguration,
					PropulsionConfiguration,
					MassProperties,
					Atmosphere,
					TrimRequest,
					Request.SolverSettings,
					TrimResult);

			FSteadyFlightSweepPoint Point{};

			Point.TrueAirspeedMetersPerSecond =
				TrueAirspeedMetersPerSecond;

			Point.bTrimConverged =
				bTrimConverged;

			if (bTrimConverged)
			{
				Point.TrimResult =
					TrimResult;

				++CandidateResult.ConvergedPointCount;

				TrimRequest.InitialAngleOfAttackRadians =
					TrimResult.AngleOfAttackRadians;

				TrimRequest.InitialElevatorRadians =
					TrimResult.ElevatorRadians;

				TrimRequest.InitialThrottle =
					TrimResult.Throttle;
			}

			CandidateResult.Points.push_back(
				std::move(Point));
		}

		OutResult =
			std::move(CandidateResult);

		return true;
	}
}