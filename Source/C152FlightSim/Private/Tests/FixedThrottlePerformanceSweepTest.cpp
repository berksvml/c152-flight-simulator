#if WITH_DEV_AUTOMATION_TESTS

#include "FlightDynamics/C152AircraftConfiguration.h"
#include "FlightDynamics/FixedThrottlePerformanceSweep.h"
#include "Misc/AutomationTest.h"

#include <cmath>
#include <limits>

namespace FixedThrottlePerformanceSweepTestData
{
	constexpr double MetersPerSecondPerKnot =
		1852.0 / 3600.0;

	bool IsFixedThrottleSweepValueNear(
		const double Actual,
		const double Expected,
		const double Tolerance = 1.0e-6)
	{
		return std::abs(Actual - Expected)
			<= Tolerance;
	}

	bool TryCreateBaselineInputs(
		C152::FlightDynamics::FC152AircraftConfiguration&
		OutAircraftConfiguration,
		C152::FlightDynamics::FPropulsionModelConfiguration&
		OutPropulsionConfiguration,
		C152::FlightDynamics::FAtmosphereState&
		OutAtmosphere)
	{
		using namespace C152::FlightDynamics;

		const FC152AircraftConfiguration AircraftConfiguration =
			FC152AircraftConfiguration::Create1979Model152();

		FPowerplantModelConfiguration PowerplantConfiguration{};

		if (!AircraftConfiguration
			.TryGetDevelopmentPowerplantConfiguration(
				PowerplantConfiguration))
		{
			return false;
		}

		FAtmosphereState Atmosphere{};

		if (!FStandardAtmosphere::TryEvaluate(
			0.0,
			Atmosphere))
		{
			return false;
		}

		OutAircraftConfiguration =
			AircraftConfiguration;

		OutPropulsionConfiguration =
			PowerplantConfiguration.Propulsion;

		OutAtmosphere =
			Atmosphere;

		return true;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FFixedThrottlePerformanceSweepValidationTest,
	"C152FlightSim.FlightDynamics."
	"FixedThrottleSweep.Validation",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FFixedThrottlePerformanceSweepValidationTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;

	(void)Parameters;

	FFixedThrottleSweepRequest Request{};

	TestFalse(
		TEXT("Default fixed-throttle sweep is invalid"),
		Request.IsValid());

	Request.FirstPointRequest
		.TrueAirspeedMetersPerSecond =
		28.0;

	Request.MaximumTrueAirspeedMetersPerSecond =
		32.0;

	Request.TrueAirspeedIncrementMetersPerSecond =
		2.0;

	TestTrue(
		TEXT("Aligned fixed-throttle sweep is valid"),
		Request.IsValid());

	Request.MaximumTrueAirspeedMetersPerSecond =
		31.0;

	TestFalse(
		TEXT("Non-aligned fixed-throttle sweep is rejected"),
		Request.IsValid());

	Request.MaximumTrueAirspeedMetersPerSecond =
		32.0;

	Request.TrueAirspeedIncrementMetersPerSecond =
		0.0;

	TestFalse(
		TEXT("Zero fixed-throttle sweep increment is rejected"),
		Request.IsValid());

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FFixedThrottleMaximumGlideEnvelopeTest,
	"C152FlightSim.FlightDynamics."
	"FixedThrottleSweep.MaximumGlideEnvelope",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FFixedThrottleMaximumGlideEnvelopeTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration,
		PropulsionConfiguration,
		Atmosphere))
	{
		AddError(
			TEXT("Failed to create maximum-glide sweep inputs."));

		return false;
	}

	FAircraftMassProperties ReferenceMassProperties =
		AircraftConfiguration
		.DevelopmentMassPropertiesEstimate;

	ReferenceMassProperties.MassKilograms =
		AircraftConfiguration.Performance
		.ReferenceMassKilograms;

	const double PublishedGlideSpeed =
		AircraftConfiguration.Performance
		.MaximumGlideSpeedIndicatedMetersPerSecond;

	FFixedThrottleSweepRequest Request{};

	Request.FirstPointRequest
		.TrueAirspeedMetersPerSecond =
		PublishedGlideSpeed
		- 4.0 * MetersPerSecondPerKnot;

	Request.FirstPointRequest.FixedThrottle =
		0.0;

	Request.FirstPointRequest
		.InitialAngleOfAttackRadians =
		DegreesToRadians(8.0);

	Request.MaximumTrueAirspeedMetersPerSecond =
		PublishedGlideSpeed
		+ 4.0 * MetersPerSecondPerKnot;

	Request.TrueAirspeedIncrementMetersPerSecond =
		2.0 * MetersPerSecondPerKnot;

	FFixedThrottleSweepResult Result{};

	const bool bSweepEvaluated =
		FFixedThrottlePerformanceSweep::TryEvaluate(
			AircraftConfiguration
			.DevelopmentAerodynamicEstimate,
			PropulsionConfiguration,
			ReferenceMassProperties,
			Atmosphere,
			Request,
			Result);

	TestTrue(
		TEXT("Maximum-glide envelope sweep evaluates"),
		bSweepEvaluated);

	if (!bSweepEvaluated)
	{
		return false;
	}

	TestTrue(
		TEXT("Maximum-glide sweep contains five points"),
		Result.Points.size() == 5);

	if (Result.Points.size() != 5)
	{
		return false;
	}

	TestTrue(
		TEXT("All maximum-glide sweep points converge"),
		Result.ConvergedPointCount == 5);

	int BestPointIndex = -1;

	double BestGlideRatio =
		-std::numeric_limits<double>::infinity();

	for (int PointIndex = 0;
		PointIndex
		< static_cast<int>(Result.Points.size());
		++PointIndex)
	{
		const FFixedThrottleSweepPoint& Point =
			Result.Points[PointIndex];

		if (!Point.bSolutionConverged
			|| Point.Result
			.FlightPathAngleRadians >= 0.0)
		{
			continue;
		}

		const double GlideRatio =
			std::cos(
				Point.Result
				.FlightPathAngleRadians)
			/ -std::sin(
				Point.Result
				.FlightPathAngleRadians);

		if (GlideRatio > BestGlideRatio)
		{
			BestGlideRatio =
				GlideRatio;

			BestPointIndex =
				PointIndex;
		}
	}

	TestTrue(
		TEXT("Maximum-glide sweep identifies an optimum"),
		BestPointIndex >= 0);

	if (BestPointIndex < 0)
	{
		return false;
	}

	const double BestGlideSpeed =
		Result.Points[BestPointIndex]
		.TrueAirspeedMetersPerSecond;

	TestTrue(
		TEXT("Sweep optimum occurs at published 60 KIAS"),
		IsFixedThrottleSweepValueNear(
			BestGlideSpeed,
			PublishedGlideSpeed,
			1.0e-6));

	TestTrue(
		TEXT("Sweep optimum reproduces published glide ratio"),
		IsFixedThrottleSweepValueNear(
			BestGlideRatio,
			9.72,
			0.02));

	TestTrue(
		TEXT("Published glide point exceeds neighboring ratios"),
		BestPointIndex > 0
		&& BestPointIndex
		< static_cast<int>(
			Result.Points.size()) - 1);

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FFixedThrottleMaximumClimbEnvelopeTest,
	"C152FlightSim.FlightDynamics."
	"FixedThrottleSweep.MaximumClimbEnvelope",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FFixedThrottleMaximumClimbEnvelopeTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration,
		PropulsionConfiguration,
		Atmosphere))
	{
		AddError(
			TEXT("Failed to create maximum-climb sweep inputs."));

		return false;
	}

	FAircraftMassProperties ReferenceMassProperties =
		AircraftConfiguration
		.DevelopmentMassPropertiesEstimate;

	ReferenceMassProperties.MassKilograms =
		AircraftConfiguration.Performance
		.ReferenceMassKilograms;

	const double PublishedClimbSpeed =
		AircraftConfiguration.Performance
		.SeaLevelMaximumRateOfClimbSpeedIndicatedMetersPerSecond;

	FFixedThrottleSweepRequest Request{};

	Request.FirstPointRequest
		.TrueAirspeedMetersPerSecond =
		PublishedClimbSpeed
		- 2.0 * MetersPerSecondPerKnot;

	Request.FirstPointRequest.FixedThrottle =
		1.0;

	Request.FirstPointRequest
		.InitialAngleOfAttackRadians =
		DegreesToRadians(5.0);

	Request.MaximumTrueAirspeedMetersPerSecond =
		PublishedClimbSpeed
		+ 2.0 * MetersPerSecondPerKnot;

	Request.TrueAirspeedIncrementMetersPerSecond =
		MetersPerSecondPerKnot;

	FFixedThrottleSweepResult Result{};

	const bool bSweepEvaluated =
		FFixedThrottlePerformanceSweep::TryEvaluate(
			AircraftConfiguration
			.DevelopmentAerodynamicEstimate,
			PropulsionConfiguration,
			ReferenceMassProperties,
			Atmosphere,
			Request,
			Result);

	TestTrue(
		TEXT("Maximum-climb envelope sweep evaluates"),
		bSweepEvaluated);

	if (!bSweepEvaluated)
	{
		return false;
	}

	TestTrue(
		TEXT("Maximum-climb sweep contains five points"),
		Result.Points.size() == 5);

	if (Result.Points.size() != 5)
	{
		return false;
	}

	TestTrue(
		TEXT("All maximum-climb sweep points converge"),
		Result.ConvergedPointCount == 5);

	int BestPointIndex = -1;

	double BestClimbRateMetersPerSecond =
		-std::numeric_limits<double>::infinity();

	for (int PointIndex = 0;
		PointIndex
		< static_cast<int>(Result.Points.size());
		++PointIndex)
	{
		const FFixedThrottleSweepPoint& Point =
			Result.Points[PointIndex];

		if (!Point.bSolutionConverged)
		{
			continue;
		}

		const double ClimbRateMetersPerSecond =
			Point.TrueAirspeedMetersPerSecond
			* std::sin(
				Point.Result
				.FlightPathAngleRadians);

		if (ClimbRateMetersPerSecond
		> BestClimbRateMetersPerSecond)
		{
			BestClimbRateMetersPerSecond =
				ClimbRateMetersPerSecond;

			BestPointIndex =
				PointIndex;
		}
	}

	TestTrue(
		TEXT("Maximum-climb sweep identifies an optimum"),
		BestPointIndex >= 0);

	if (BestPointIndex < 0)
	{
		return false;
	}

	const double BestClimbSpeed =
		Result.Points[BestPointIndex]
		.TrueAirspeedMetersPerSecond;

	TestTrue(
		TEXT("Maximum climb occurs within one knot of published speed"),
		std::abs(
			BestClimbSpeed
			- PublishedClimbSpeed)
		<= MetersPerSecondPerKnot
		+ 1.0e-6);

	TestTrue(
		TEXT("Peak climb rate matches published performance"),
		IsFixedThrottleSweepValueNear(
			BestClimbRateMetersPerSecond,
			AircraftConfiguration.Performance
			.SeaLevelMaximumRateOfClimbMetersPerSecond,
			0.01));

	const FFixedThrottleSweepPoint&
		PublishedSpeedPoint =
		Result.Points[2];

	const double PublishedSpeedClimbRate =
		PublishedSpeedPoint
		.TrueAirspeedMetersPerSecond
		* std::sin(
			PublishedSpeedPoint.Result
			.FlightPathAngleRadians);

	TestTrue(
		TEXT("Published 67-KIAS point reproduces 715 feet per minute"),
		IsFixedThrottleSweepValueNear(
			PublishedSpeedClimbRate,
			AircraftConfiguration.Performance
			.SeaLevelMaximumRateOfClimbMetersPerSecond,
			0.01));

	return true;
}

#endif