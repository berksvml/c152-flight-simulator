#include "FlightDynamics/FixedThrottlePerformanceSweep.h"

#include <cmath>
#include <utility>

namespace FixedThrottlePerformanceSweepInternal
{
	constexpr double MinimumPositiveValue =
		1.0e-12;

	constexpr double IntervalCountTolerance =
		1.0e-9;

	constexpr double MaximumIntervalCount =
		1000.0;

	bool IsAtmosphereValid(
		const C152::FlightDynamics::FAtmosphereState& Atmosphere)
	{
		return std::isfinite(Atmosphere.TemperatureKelvin)
			&& std::isfinite(Atmosphere.PressurePascals)
			&& std::isfinite(
				Atmosphere.DensityKilogramsPerCubicMeter)
			&& std::isfinite(
				Atmosphere.SpeedOfSoundMetersPerSecond)
			&& Atmosphere.TemperatureKelvin
				> MinimumPositiveValue
			&& Atmosphere.PressurePascals
				> MinimumPositiveValue
			&& Atmosphere.DensityKilogramsPerCubicMeter
				> MinimumPositiveValue
			&& Atmosphere.SpeedOfSoundMetersPerSecond
				> MinimumPositiveValue;
	}
}

namespace C152::FlightDynamics
{
	bool FFixedThrottleSweepRequest::IsValid() const
	{
		if (!FirstPointRequest.IsValid()
			|| !SolverSettings.IsValid()
			|| !std::isfinite(
				MaximumTrueAirspeedMetersPerSecond)
			|| !std::isfinite(
				TrueAirspeedIncrementMetersPerSecond))
		{
			return false;
		}

		if (MaximumTrueAirspeedMetersPerSecond
			< FirstPointRequest
			.TrueAirspeedMetersPerSecond
			|| TrueAirspeedIncrementMetersPerSecond
			<= FixedThrottlePerformanceSweepInternal::
			MinimumPositiveValue)
		{
			return false;
		}

		const double RawIntervalCount =
			(MaximumTrueAirspeedMetersPerSecond
				- FirstPointRequest
				.TrueAirspeedMetersPerSecond)
			/ TrueAirspeedIncrementMetersPerSecond;

		if (!std::isfinite(RawIntervalCount)
			|| RawIntervalCount
			> FixedThrottlePerformanceSweepInternal::
			MaximumIntervalCount)
		{
			return false;
		}

		const double RoundedIntervalCount =
			std::round(RawIntervalCount);

		return std::abs(
			RawIntervalCount
			- RoundedIntervalCount)
			<= FixedThrottlePerformanceSweepInternal::
			IntervalCountTolerance;
	}

	bool FFixedThrottlePerformanceSweep::TryEvaluate(
		const FAerodynamicModelConfiguration&
		AerodynamicConfiguration,
		const FPropulsionModelConfiguration&
		PropulsionConfiguration,
		const FAircraftMassProperties& MassProperties,
		const FAtmosphereState& Atmosphere,
		const FFixedThrottleSweepRequest& Request,
		FFixedThrottleSweepResult& OutResult)
	{
		if (!AerodynamicConfiguration.IsValid()
			|| !PropulsionConfiguration.IsValid()
			|| !MassProperties.IsValid()
			|| !FixedThrottlePerformanceSweepInternal::
			IsAtmosphereValid(Atmosphere)
			|| !Request.IsValid())
		{
			return false;
		}

		const double RawIntervalCount =
			(Request.MaximumTrueAirspeedMetersPerSecond
				- Request.FirstPointRequest
				.TrueAirspeedMetersPerSecond)
			/ Request
			.TrueAirspeedIncrementMetersPerSecond;

		const int IntervalCount =
			static_cast<int>(
				std::llround(RawIntervalCount));

		FFixedThrottleSweepResult CandidateResult{};

		CandidateResult.Points.reserve(
			IntervalCount + 1);

		FFixedThrottleFlightPathRequest
			PointRequest =
			Request.FirstPointRequest;

		for (int PointIndex = 0;
			PointIndex <= IntervalCount;
			++PointIndex)
		{
			const double TrueAirspeedMetersPerSecond =
				PointIndex == IntervalCount
				? Request
				.MaximumTrueAirspeedMetersPerSecond
				: Request.FirstPointRequest
				.TrueAirspeedMetersPerSecond
				+ PointIndex
				* Request
				.TrueAirspeedIncrementMetersPerSecond;

			PointRequest.TrueAirspeedMetersPerSecond =
				TrueAirspeedMetersPerSecond;

			FSteadyFlightTrimResult PointResult{};

			const bool bSolutionConverged =
				FFixedThrottleFlightPathSolver::
				TrySolve(
					AerodynamicConfiguration,
					PropulsionConfiguration,
					MassProperties,
					Atmosphere,
					PointRequest,
					Request.SolverSettings,
					PointResult);

			FFixedThrottleSweepPoint Point{};

			Point.TrueAirspeedMetersPerSecond =
				TrueAirspeedMetersPerSecond;

			Point.bSolutionConverged =
				bSolutionConverged;

			if (bSolutionConverged)
			{
				Point.Result =
					PointResult;

				++CandidateResult.ConvergedPointCount;

				PointRequest
					.InitialAngleOfAttackRadians =
					PointResult.AngleOfAttackRadians;
			}

			CandidateResult.Points.push_back(
				std::move(Point));
		}

		OutResult =
			std::move(CandidateResult);

		return true;
	}
}