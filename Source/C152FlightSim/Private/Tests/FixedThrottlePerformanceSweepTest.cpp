#if WITH_DEV_AUTOMATION_TESTS

#include "FlightDynamics/C152AircraftConfiguration.h"
#include "FlightDynamics/FixedThrottlePerformanceSweep.h"
#include "Misc/AutomationTest.h"
#include "CoreMinimal.h"
#include "FlightDynamics/C152Simulation.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace FixedThrottlePerformanceSweepTestData
{
	constexpr double MetersPerSecondPerKnot =
		1852.0 / 3600.0;

	static void LogC152DemoSweep(
		const C152::FlightDynamics::FFixedThrottleSweepResult& Sweep,
		const double MassKilograms,
		const double FixedThrottle)
	{
		using C152::FlightDynamics::DegreesToRadians;

		const bool bPowerOff = FixedThrottle == 0.0;
		const TCHAR* Scenario = bPowerOff ? TEXT("Glide") : TEXT("Climb");

		UE_LOG(LogTemp, Display,
			TEXT("[C152 Demo] %s | ISA sea level | calm air | mass=%.1f kg | throttle=%.0f%%"),
			Scenario, MassKilograms, 100.0 * FixedThrottle);

		for (const auto& Point : Sweep.Points)
		{
			const double SpeedMetersPerSecond = Point.TrueAirspeedMetersPerSecond;
			const double SpeedKnots = SpeedMetersPerSecond / MetersPerSecondPerKnot;

			if (!Point.bSolutionConverged)
			{
				UE_LOG(LogTemp, Display,
					TEXT("[C152 Demo] %s | TAS=%.1f kt | no converged trim"),
					Scenario, SpeedKnots);
				continue;
			}

			const auto& Trim = Point.Result;
			const double Gamma = Trim.FlightPathAngleRadians;
			const double SineGamma = std::sin(Gamma);
			const double VerticalRateFeetPerMinute =
				SpeedMetersPerSecond * SineGamma * (60.0 / 0.3048);

			const FString Metric = bPowerOff && SineGamma < -1.0e-9
				? FString::Printf(TEXT("glide ratio=%.3f:1"), std::cos(Gamma) / -SineGamma)
				: FString::Printf(TEXT("vertical rate=%+.1f ft/min"), VerticalRateFeetPerMinute);

			UE_LOG(LogTemp, Display,
				TEXT("[C152 Demo] %s | TAS=%.1f kt | alpha=%+.2f deg | %s | residual=%.2e"),
				Scenario, SpeedKnots, Trim.AngleOfAttackRadians / DegreesToRadians(1.0),
				*Metric, Trim.NormalizedResidual);
		}
	}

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

	LogC152DemoSweep(
		Result,
		ReferenceMassProperties.MassKilograms,
		Request.FirstPointRequest.FixedThrottle);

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

	LogC152DemoSweep(
		Result,
		ReferenceMassProperties.MassKilograms,
		Request.FirstPointRequest.FixedThrottle);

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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FFixedThrottlePowerOffTrimBoundaryTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.PowerOffTrimBoundary",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FFixedThrottlePowerOffTrimBoundaryTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration, PropulsionConfiguration, Atmosphere))
	{
		AddError(TEXT("Failed to create power-off trim boundary inputs."));
		return false;
	}

	FAircraftMassProperties ReferenceMassProperties =
		AircraftConfiguration.DevelopmentMassPropertiesEstimate;
	ReferenceMassProperties.MassKilograms =
		AircraftConfiguration.Performance.ReferenceMassKilograms;

	// Regression for the current model configuration, not a POH stall test.
	FFixedThrottleFlightPathRequest Request{};
	Request.FixedThrottle = 0.0;
	Request.TrueAirspeedMetersPerSecond = 48.51 * MetersPerSecondPerKnot;
	Request.InitialAngleOfAttackRadians = DegreesToRadians(12.914);

	FFixedThrottleFlightPathSolverSettings Settings{};
	Settings.BracketScanIntervalCount = 2000;

	FSteadyFlightTrimResult Trim{};
	const bool bUpperPointConverged = FFixedThrottleFlightPathSolver::TrySolve(
		AircraftConfiguration.DevelopmentAerodynamicEstimate,
		PropulsionConfiguration,
		ReferenceMassProperties,
		Atmosphere,
		Request,
		Settings,
		Trim);

	if (!TestTrue(TEXT("Power-off trim converges at 48.51 kt TAS"),
		bUpperPointConverged))
	{
		return false;
	}

	TestTrue(TEXT("The upper point satisfies the trim residual check"),
		std::isfinite(Trim.NormalizedResidual)
		&& Trim.NormalizedResidual <= 1.0e-8);

	Request.TrueAirspeedMetersPerSecond = 48.50 * MetersPerSecondPerKnot;
	Request.InitialAngleOfAttackRadians = Trim.AngleOfAttackRadians;

	FSteadyFlightTrimResult LowerTrim{};
	const bool bLowerPointConverged = FFixedThrottleFlightPathSolver::TrySolve(
		AircraftConfiguration.DevelopmentAerodynamicEstimate,
		PropulsionConfiguration,
		ReferenceMassProperties,
		Atmosphere,
		Request,
		Settings,
		LowerTrim);

	TestFalse(TEXT("No power-off trim is found at 48.50 kt TAS"),
		bLowerPointConverged);

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlideLongitudinalStaticStabilityTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlideLongitudinalStaticStability",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152GlideLongitudinalStaticStabilityTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration, PropulsionConfiguration, Atmosphere))
	{
		AddError(TEXT("Failed to create glide stability test inputs."));
		return false;
	}

	FAircraftMassProperties MassProperties =
		AircraftConfiguration.DevelopmentMassPropertiesEstimate;
	MassProperties.MassKilograms =
		AircraftConfiguration.Performance.ReferenceMassKilograms;

	const auto& AeroConfiguration =
		AircraftConfiguration.DevelopmentAerodynamicEstimate;

	FFixedThrottleFlightPathRequest Request{};
	Request.TrueAirspeedMetersPerSecond = 60.0 * MetersPerSecondPerKnot;
	Request.FixedThrottle = 0.0;
	Request.InitialAngleOfAttackRadians = DegreesToRadians(8.0);

	FSteadyFlightTrimResult Trim{};
	if (!TestTrue(TEXT("Power-off glide trim converges at 60 kt TAS"),
		FFixedThrottleFlightPathSolver::TrySolve(
			AeroConfiguration, PropulsionConfiguration,
			MassProperties, Atmosphere, Request, Trim)))
	{
		return false;
	}

	FAerodynamicModel AeroModel{};
	if (!TestTrue(TEXT("Aerodynamic configuration is accepted"),
		AeroModel.SetConfiguration(AeroConfiguration)))
	{
		return false;
	}

	const auto TryEvaluatePitchCoefficient =
		[&](const double Alpha, double& OutCm)
		{
			// Rotate the air-relative velocity without changing its magnitude.
			FAircraftState State = Trim.AircraftState;
			const double Speed = Request.TrueAirspeedMetersPerSecond;
			State.VelocityBodyMetersPerSecond = FVector3{
				Speed * std::cos(Alpha),
				0.0,
				Speed * std::sin(Alpha)
			};

			FAirData AirData{};
			if (!FAirDataModel::TryEvaluate(
				State, Atmosphere, FVector3{}, AirData))
			{
				return false;
			}

			FBodyForcesAndMoments Loads{};
			FAerodynamicCoefficients Coefficients{};
			if (!AeroModel.TryEvaluate(
				AirData, FVector3{}, Trim.ControlSurfaceState,
				Loads, Coefficients))
			{
				return false;
			}

			OutCm = Coefficients.PitchMomentCoefficient;
			return true;
		};

	const double AlphaStep = DegreesToRadians(0.5);
	double CmBelow = 0.0;
	double CmAbove = 0.0;

	if (!TestTrue(TEXT("Both angle-of-attack perturbations evaluate"),
		TryEvaluatePitchCoefficient(
			Trim.AngleOfAttackRadians - AlphaStep, CmBelow)
		&& TryEvaluatePitchCoefficient(
			Trim.AngleOfAttackRadians + AlphaStep, CmAbove)))
	{
		return false;
	}

	const double CmTrim = Trim.AerodynamicCoefficients.PitchMomentCoefficient;
	const double CmAlpha = (CmAbove - CmBelow) / (2.0 * AlphaStep);

	TestTrue(TEXT("Lower angle of attack gives a nose-up moment increment"),
		CmBelow > CmTrim);
	TestTrue(TEXT("Higher angle of attack gives a nose-down moment increment"),
		CmAbove < CmTrim);

	AddInfo(FString::Printf(
		TEXT("60 kt power-off glide: Cm_alpha = %+.6f per rad"),
		CmAlpha));

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlidePitchDampingTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlidePitchDamping",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152GlidePitchDampingTest::RunTest(const FString& Parameters)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration, PropulsionConfiguration, Atmosphere))
	{
		AddError(TEXT("Failed to create glide pitch damping test inputs."));
		return false;
	}

	FAircraftMassProperties MassProperties =
		AircraftConfiguration.DevelopmentMassPropertiesEstimate;
	MassProperties.MassKilograms =
		AircraftConfiguration.Performance.ReferenceMassKilograms;

	const auto& AeroConfiguration =
		AircraftConfiguration.DevelopmentAerodynamicEstimate;

	FFixedThrottleFlightPathRequest Request{};
	Request.TrueAirspeedMetersPerSecond = 60.0 * MetersPerSecondPerKnot;
	Request.FixedThrottle = 0.0;
	Request.InitialAngleOfAttackRadians = DegreesToRadians(8.0);

	FSteadyFlightTrimResult Trim{};
	if (!TestTrue(TEXT("Power-off glide trim converges at 60 kt TAS"),
		FFixedThrottleFlightPathSolver::TrySolve(
			AeroConfiguration, PropulsionConfiguration,
			MassProperties, Atmosphere, Request, Trim)))
	{
		return false;
	}

	FAerodynamicModel AeroModel{};
	if (!TestTrue(TEXT("Aerodynamic configuration is accepted"),
		AeroModel.SetConfiguration(AeroConfiguration)))
	{
		return false;
	}

	const auto TryEvaluatePitchCoefficient =
		[&](double PitchRate, double& OutCm)
		{
			FBodyForcesAndMoments Loads{};
			FAerodynamicCoefficients Coefficients{};

			if (!AeroModel.TryEvaluate(
				Trim.AirData, FVector3{ 0.0, PitchRate, 0.0 },
				Trim.ControlSurfaceState, Loads, Coefficients))
			{
				return false;
			}

			OutCm = Coefficients.PitchMomentCoefficient;
			return true;
		};

	const double PitchRateStep = DegreesToRadians(5.0);
	double CmNegativeRate = 0.0;
	double CmPositiveRate = 0.0;

	if (!TestTrue(TEXT("Both pitch-rate perturbations evaluate"),
		TryEvaluatePitchCoefficient(-PitchRateStep, CmNegativeRate)
		&& TryEvaluatePitchCoefficient(PitchRateStep, CmPositiveRate)))
	{
		return false;
	}

	const double CmTrim = Trim.AerodynamicCoefficients.PitchMomentCoefficient;

	TestTrue(TEXT("Nose-down rotation gives a nose-up moment increment"),
		CmNegativeRate > CmTrim);
	TestTrue(TEXT("Nose-up rotation gives a nose-down moment increment"),
		CmPositiveRate < CmTrim);

	const double NormalizedRateStep =
		PitchRateStep * AeroConfiguration.ReferenceChordMeters
		/ (2.0 * Trim.AirData.TrueAirspeedMetersPerSecond);

	const double CmQ =
		(CmPositiveRate - CmNegativeRate) / (2.0 * NormalizedRateStep);

	AddInfo(FString::Printf(
		TEXT("60 kt power-off glide: Cm_q = %+.6f (normalized pitch rate)"),
		CmQ));

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlideTrimPropagationTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlideTrimPropagation",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	static bool RunC152GlideTrimPropagationCase(
		FAutomationTestBase& Test,
		double InitialPitchRateRadiansPerSecond,
		double InitialTasOffsetMetersPerSecond = 0.0,
		double InitialSideslipRadians = 0.0)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration, PropulsionConfiguration, Atmosphere))
	{
		Test.AddError(TEXT("Failed to create glide propagation test inputs."));
		return false;
	}

	FAircraftMassProperties MassProperties =
		AircraftConfiguration.DevelopmentMassPropertiesEstimate;
	MassProperties.MassKilograms =
		AircraftConfiguration.Performance.ReferenceMassKilograms;

	const auto& AeroConfiguration =
		AircraftConfiguration.DevelopmentAerodynamicEstimate;

	FFixedThrottleFlightPathRequest Request{};
	Request.TrueAirspeedMetersPerSecond = 60.0 * MetersPerSecondPerKnot;
	Request.FixedThrottle = 0.0;
	Request.InitialAngleOfAttackRadians = DegreesToRadians(8.0);

	FSteadyFlightTrimResult Trim{};
	if (!Test.TestTrue(TEXT("Power-off glide trim converges at 60 kt TAS"),
		FFixedThrottleFlightPathSolver::TrySolve(
			AeroConfiguration, PropulsionConfiguration,
			MassProperties, Atmosphere, Request, Trim)))
	{
		return false;
	}

	FAerodynamicModel AeroModel{};
	FPropulsionModel PropulsionModel{};
	if (!AeroModel.SetConfiguration(AeroConfiguration)
		|| !PropulsionModel.SetConfiguration(PropulsionConfiguration))
	{
		Test.AddError(TEXT("Failed to configure the external load models."));
		return false;
	}

	FC152Simulation Simulation{};
	FC152SimulationConfiguration Dynamics{};
	Dynamics.MassProperties = MassProperties;
	Dynamics.GravityAccelerationNedMetersPerSecondSquared = FVector3{
		0.0, 0.0, Request.GravityAccelerationMetersPerSecondSquared
	};

	if (!Test.TestTrue(TEXT("6-DoF dynamics configuration is accepted"),
		Simulation.SetDynamicsConfiguration(Dynamics)))
	{
		return false;
	}

	// Leave the built-in aircraft models disabled. The external load
	// models use the solved control state directly, with no actuator ramp.
	FAircraftState InitialState = Trim.AircraftState;
	InitialState.AngularRateBodyRadiansPerSecond.Y =
		InitialPitchRateRadiansPerSecond;

	const bool bSpeedPerturbation = InitialTasOffsetMetersPerSecond != 0.0;

	if (bSpeedPerturbation)
	{
		const double TrimTas = Trim.AirData.TrueAirspeedMetersPerSecond;
		const double SpeedScale =
			(TrimTas + InitialTasOffsetMetersPerSecond) / TrimTas;

		auto& Velocity = InitialState.VelocityBodyMetersPerSecond;
		Velocity.X *= SpeedScale;
		Velocity.Y *= SpeedScale;
		Velocity.Z *= SpeedScale;
	}
	const bool bSideslipPerturbation = InitialSideslipRadians != 0.0;

	if (bSideslipPerturbation)
	{
		const double Speed = Trim.AirData.TrueAirspeedMetersPerSecond;
		const double Alpha = Trim.AngleOfAttackRadians;
		const double SpeedInBodyXZ = Speed * std::cos(InitialSideslipRadians);

		InitialState.VelocityBodyMetersPerSecond = FVector3{
			SpeedInBodyXZ * std::cos(Alpha),
			Speed * std::sin(InitialSideslipRadians),
			SpeedInBodyXZ * std::sin(Alpha)
		};
	}

	Simulation.Reset(InitialState);
	const double Dt = Simulation.GetFixedDeltaSeconds();

	double MaxTasDrift = 0.0;
	double EarlyPeakTasDeviation = 0.0;
	double LatePeakTasDeviation = 0.0;
	double MaxAlphaDrift = 0.0;
	double MaxPitchRate = 0.0;
	double EarlyPeakPitchRate = std::abs(InitialPitchRateRadiansPerSecond);
	double LatePeakPitchRate = 0.0;

	FAirData AirData = Trim.AirData;

	if ((bSpeedPerturbation || bSideslipPerturbation)
		&& (!FAirDataModel::TryEvaluate(
			Simulation.GetAircraftState(), Atmosphere, FVector3{}, AirData)
			|| !AirData.bFlowAnglesValid))
	{
		Test.AddError(TEXT("Initial air-data evaluation failed after the velocity perturbation."));
		return false;
	}

	const auto LogSpeedResponse = [&](int CompletedSteps)
		{
			const auto& State = Simulation.GetAircraftState();
			const auto& Velocity = State.VelocityBodyMetersPerSecond;
			const auto DownAxisBody = State.AttitudeBodyToNed.InverseRotateVector(
				FVector3{ 0.0, 0.0, 1.0 });

			const double VelocityDown =
				DownAxisBody.X * Velocity.X
				+ DownAxisBody.Y * Velocity.Y
				+ DownAxisBody.Z * Velocity.Z;

			// With zero wind, the velocity magnitude is TAS.
			// Flight-path angle is positive in a climb (negative NED Down).
			const double Gamma = std::asin(std::clamp(
				-VelocityDown / AirData.TrueAirspeedMetersPerSecond, -1.0, 1.0));

			Test.AddInfo(FString::Printf(
				TEXT("Glide speed response: t=%.1f s, TAS=%.4f kt, gamma=%+.4f deg"),
				CompletedSteps * Dt,
				AirData.TrueAirspeedMetersPerSecond / MetersPerSecondPerKnot,
				Gamma / DegreesToRadians(1.0)));
		};

	if (bSpeedPerturbation)
	{
		LogSpeedResponse(0);
	}

	const auto LogSideslipResponse = [&](int CompletedSteps)
		{
			const auto& Rates =
				Simulation.GetAircraftState().AngularRateBodyRadiansPerSecond;
			const double RadiansPerDegree = DegreesToRadians(1.0);

			Test.AddInfo(FString::Printf(
				TEXT("Glide sideslip response: t=%.1f s, beta=%+.4f deg, p=%+.4f deg/s, r=%+.4f deg/s"),
				CompletedSteps * Dt,
				AirData.SideslipAngleRadians / RadiansPerDegree,
				Rates.X / RadiansPerDegree,
				Rates.Z / RadiansPerDegree));
		};

	if (bSideslipPerturbation)
	{
		LogSideslipResponse(0);
	}

	const int TotalSteps = bSideslipPerturbation ? 2400
		: (bSpeedPerturbation ? 7200 : 600);
	int SideslipStepsCompleted = 0;
	double LatePeakSideslip = 0.0;
	double LatePeakRollRate = 0.0;
	double LatePeakYawRate = 0.0;

	for (int StepIndex = 0; StepIndex < TotalSteps; ++StepIndex)
	{
		const auto& State = Simulation.GetAircraftState();

		FBodyForcesAndMoments AeroLoads{};
		FAerodynamicCoefficients Coefficients{};
		FBodyForcesAndMoments PropulsionLoads{};
		FPropulsionOutput PropulsionOutput{};

		if (!AeroModel.TryEvaluate(
			AirData, State.AngularRateBodyRadiansPerSecond,
			Trim.ControlSurfaceState, AeroLoads, Coefficients)
			|| !PropulsionModel.TryEvaluate(
				Trim.Throttle, Atmosphere.DensityKilogramsPerCubicMeter,
				std::max(0.0, AirData.RelativeVelocityBodyMetersPerSecond.X),
				PropulsionLoads, PropulsionOutput))
		{
			Test.AddError(TEXT("External load evaluation failed."));
			return false;
		}

		AeroLoads.ForceBodyNewtons += PropulsionLoads.ForceBodyNewtons;
		AeroLoads.MomentBodyNewtonMeters += PropulsionLoads.MomentBodyNewtonMeters;
		Simulation.SetAppliedBodyLoads(AeroLoads);

		const auto StepCount = Simulation.Advance(FControlCommand{}, Dt);
		if (StepCount != 1U || !Simulation.WasLastDynamicsStepSuccessful())
		{
			Test.AddError(FString::Printf(
				TEXT("Expected one successful 6-DoF step at index %d."),
				StepIndex));
			return false;
		}

		const auto& NextState = Simulation.GetAircraftState();
		if (!FAirDataModel::TryEvaluate(
			NextState, Atmosphere, FVector3{}, AirData)
			|| !AirData.bFlowAnglesValid)
		{
			Test.AddError(TEXT("Air-data evaluation failed after propagation."));
			return false;
		}
		if (bSpeedPerturbation && (StepIndex + 1) % 240 == 0)
		{
			LogSpeedResponse(StepIndex + 1);
		}

		if (bSideslipPerturbation && (StepIndex + 1) % 60 == 0)
		{
			LogSideslipResponse(StepIndex + 1);
		}

		if (bSideslipPerturbation)
		{
			++SideslipStepsCompleted;

			// Last two seconds at the current 120 Hz fixed step.
			if (StepIndex >= TotalSteps - 240)
			{
				const auto& Rates = NextState.AngularRateBodyRadiansPerSecond;

				LatePeakSideslip = std::max(
					LatePeakSideslip, std::abs(AirData.SideslipAngleRadians));
				LatePeakRollRate = std::max(LatePeakRollRate, std::abs(Rates.X));
				LatePeakYawRate = std::max(LatePeakYawRate, std::abs(Rates.Z));
			}
		}

		if (bSpeedPerturbation)
		{
			const double TimeSeconds = (StepIndex + 1) * Dt;
			const double TasDeviation = std::abs(
				AirData.TrueAirspeedMetersPerSecond
				- Trim.AirData.TrueAirspeedMetersPerSecond);

			if (TimeSeconds >= 8.0 && TimeSeconds <= 28.0)
			{
				EarlyPeakTasDeviation = std::max(EarlyPeakTasDeviation, TasDeviation);
			}

			if (TimeSeconds >= 40.0 && TimeSeconds <= 60.0)
			{
				LatePeakTasDeviation = std::max(LatePeakTasDeviation, TasDeviation);
			}
		}

		MaxTasDrift = std::max(MaxTasDrift, std::abs(
			AirData.TrueAirspeedMetersPerSecond - Trim.AirData.TrueAirspeedMetersPerSecond));
		MaxAlphaDrift = std::max(MaxAlphaDrift, std::abs(
			AirData.AngleOfAttackRadians - Trim.AirData.AngleOfAttackRadians));
		MaxPitchRate = std::max(MaxPitchRate, std::abs(
			NextState.AngularRateBodyRadiansPerSecond.Y));
		const double AbsPitchRate = std::abs(
			NextState.AngularRateBodyRadiansPerSecond.Y);

		if (StepIndex < 120)
		{
			EarlyPeakPitchRate = std::max(EarlyPeakPitchRate, AbsPitchRate);
		}
		if (StepIndex >= 480)
		{
			LatePeakPitchRate = std::max(LatePeakPitchRate, AbsPitchRate);
		}
	}

	if (bSideslipPerturbation)
	{
		if (!Test.TestTrue(TEXT("The full sideslip response was simulated"),
			SideslipStepsCompleted == TotalSteps))
		{
			return false;
		}

		const double LateSideslipLimit = DegreesToRadians(0.05);
		const double LateRateLimit = DegreesToRadians(0.05);

		return Test.TestTrue(
			TEXT("Sideslip, roll rate and yaw rate stay small in the final two seconds"),
			LatePeakSideslip < LateSideslipLimit
			&& LatePeakRollRate < LateRateLimit
			&& LatePeakYawRate < LateRateLimit);
	}

	if (bSpeedPerturbation)
	{
		if (!Test.TestTrue(TEXT("The early window captures a speed response"),
			EarlyPeakTasDeviation > 0.1 * MetersPerSecondPerKnot))
		{
			return false;
		}

		Test.AddInfo(FString::Printf(
			TEXT("Glide TAS decay: early peak=%.4f kt, late peak=%.4f kt, ratio=%.3f"),
			EarlyPeakTasDeviation / MetersPerSecondPerKnot,
			LatePeakTasDeviation / MetersPerSecondPerKnot,
			LatePeakTasDeviation / EarlyPeakTasDeviation));

		return Test.TestTrue(
			TEXT("Late peak TAS deviation is below 85 percent of the early peak"),
			LatePeakTasDeviation < 0.85 * EarlyPeakTasDeviation);
	}

	if (InitialPitchRateRadiansPerSecond != 0.0)
	{
		const double RadiansPerDegree = DegreesToRadians(1.0);

		Test.AddInfo(FString::Printf(
			TEXT("Glide pitch response: initial q=%+.6f deg/s, early peak |q|=%.6f deg/s, late peak |q|=%.6f deg/s, final q=%+.6f deg/s"),
			InitialPitchRateRadiansPerSecond / RadiansPerDegree,
			EarlyPeakPitchRate / RadiansPerDegree,
			LatePeakPitchRate / RadiansPerDegree,
			Simulation.GetAircraftState().AngularRateBodyRadiansPerSecond.Y
			/ RadiansPerDegree));
		Test.TestTrue(
			TEXT("Late peak pitch rate is less than half the early peak"),
			LatePeakPitchRate < 0.5 * EarlyPeakPitchRate);
		return true;
	}

	Test.AddInfo(FString::Printf(
		TEXT("Glide trim baseline: max dTAS=%.3e m/s, max dAlpha=%.3e rad, max |q|=%.3e rad/s"),
		MaxTasDrift, MaxAlphaDrift, MaxPitchRate));

	Test.TestTrue(TEXT("TAS stays near trim"), MaxTasDrift < 1.0e-5);
	Test.TestTrue(TEXT("Angle of attack stays near trim"), MaxAlphaDrift < 1.0e-6);
	Test.TestTrue(TEXT("Pitch rate stays near zero"), MaxPitchRate < 1.0e-6);

	return true;
}

bool FC152GlideTrimPropagationTest::RunTest(const FString& Parameters)
{
	(void)Parameters;
	return RunC152GlideTrimPropagationCase(*this, 0.0);
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlidePitchRateResponseTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlidePitchRateResponse",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152GlidePitchRateResponseTest::RunTest(const FString& Parameters)
{
	(void)Parameters;
	return RunC152GlideTrimPropagationCase(
		*this, C152::FlightDynamics::DegreesToRadians(1.0));
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlideSpeedPerturbationTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlideSpeedPerturbation",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152GlideSpeedPerturbationTest::RunTest(const FString& Parameters)
{
	(void)Parameters;

	return RunC152GlideTrimPropagationCase(
		*this, 0.0, FixedThrottlePerformanceSweepTestData::MetersPerSecondPerKnot);
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlideDirectionalStaticStabilityTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlideDirectionalStaticStability",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152GlideDirectionalStaticStabilityTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration, PropulsionConfiguration, Atmosphere))
	{
		AddError(TEXT("Failed to create directional stability test inputs."));
		return false;
	}

	FAircraftMassProperties MassProperties =
		AircraftConfiguration.DevelopmentMassPropertiesEstimate;
	MassProperties.MassKilograms =
		AircraftConfiguration.Performance.ReferenceMassKilograms;

	const auto& AeroConfiguration =
		AircraftConfiguration.DevelopmentAerodynamicEstimate;

	FFixedThrottleFlightPathRequest Request{};
	Request.TrueAirspeedMetersPerSecond = 60.0 * MetersPerSecondPerKnot;
	Request.FixedThrottle = 0.0;
	Request.InitialAngleOfAttackRadians = DegreesToRadians(8.0);

	FSteadyFlightTrimResult Trim{};
	if (!TestTrue(TEXT("Power-off glide trim converges at 60 kt TAS"),
		FFixedThrottleFlightPathSolver::TrySolve(
			AeroConfiguration, PropulsionConfiguration,
			MassProperties, Atmosphere, Request, Trim)))
	{
		return false;
	}

	FAerodynamicModel AeroModel{};
	if (!TestTrue(TEXT("Aerodynamic configuration is accepted"),
		AeroModel.SetConfiguration(AeroConfiguration)))
	{
		return false;
	}

	const auto TryEvaluateYawCoefficient =
		[&](double Beta, double& OutCn)
		{
			FAircraftState State = Trim.AircraftState;
			const double Speed = Trim.AirData.TrueAirspeedMetersPerSecond;
			const double Alpha = Trim.AngleOfAttackRadians;
			const double LongitudinalSpeed = Speed * std::cos(Beta);

			// Change sideslip without changing TAS or angle of attack.
			State.VelocityBodyMetersPerSecond = FVector3{
				LongitudinalSpeed * std::cos(Alpha),
				Speed * std::sin(Beta),
				LongitudinalSpeed * std::sin(Alpha)
			};

			FAirData AirData{};
			if (!FAirDataModel::TryEvaluate(
				State, Atmosphere, FVector3{}, AirData)
				|| !AirData.bFlowAnglesValid)
			{
				return false;
			}

			FBodyForcesAndMoments Loads{};
			FAerodynamicCoefficients Coefficients{};
			if (!AeroModel.TryEvaluate(
				AirData, FVector3{}, Trim.ControlSurfaceState,
				Loads, Coefficients))
			{
				return false;
			}

			OutCn = Coefficients.YawMomentCoefficient;
			return true;
		};

	const double BetaStep = DegreesToRadians(0.5);
	double CnNegativeBeta = 0.0;
	double CnPositiveBeta = 0.0;

	if (!TestTrue(TEXT("Both sideslip perturbations evaluate"),
		TryEvaluateYawCoefficient(-BetaStep, CnNegativeBeta)
		&& TryEvaluateYawCoefficient(BetaStep, CnPositiveBeta)))
	{
		return false;
	}

	const double CnTrim = Trim.AerodynamicCoefficients.YawMomentCoefficient;
	const double CnBeta = (CnPositiveBeta - CnNegativeBeta) / (2.0 * BetaStep);

	TestTrue(TEXT("Negative sideslip produces a nose-left moment increment"),
		CnNegativeBeta < CnTrim);
	TestTrue(TEXT("Positive sideslip produces a nose-right moment increment"),
		CnPositiveBeta > CnTrim);

	AddInfo(FString::Printf(
		TEXT("60 kt power-off glide: Cn_beta = %+.6f per rad"),
		CnBeta));

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlideYawDampingTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlideYawDamping",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152GlideYawDampingTest::RunTest(const FString& Parameters)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration, PropulsionConfiguration, Atmosphere))
	{
		AddError(TEXT("Failed to create yaw damping test inputs."));
		return false;
	}

	FAircraftMassProperties MassProperties =
		AircraftConfiguration.DevelopmentMassPropertiesEstimate;
	MassProperties.MassKilograms =
		AircraftConfiguration.Performance.ReferenceMassKilograms;

	const auto& AeroConfiguration =
		AircraftConfiguration.DevelopmentAerodynamicEstimate;

	FFixedThrottleFlightPathRequest Request{};
	Request.TrueAirspeedMetersPerSecond = 60.0 * MetersPerSecondPerKnot;
	Request.FixedThrottle = 0.0;
	Request.InitialAngleOfAttackRadians = DegreesToRadians(8.0);

	FSteadyFlightTrimResult Trim{};
	if (!TestTrue(TEXT("Power-off glide trim converges at 60 kt TAS"),
		FFixedThrottleFlightPathSolver::TrySolve(
			AeroConfiguration, PropulsionConfiguration,
			MassProperties, Atmosphere, Request, Trim)))
	{
		return false;
	}

	FAerodynamicModel AeroModel{};
	if (!TestTrue(TEXT("Aerodynamic configuration is accepted"),
		AeroModel.SetConfiguration(AeroConfiguration)))
	{
		return false;
	}

	const auto TryEvaluateYawCoefficient =
		[&](double YawRate, double& OutCn)
		{
			FBodyForcesAndMoments Loads{};
			FAerodynamicCoefficients Coefficients{};

			if (!AeroModel.TryEvaluate(
				Trim.AirData, FVector3{ 0.0, 0.0, YawRate },
				Trim.ControlSurfaceState, Loads, Coefficients))
			{
				return false;
			}

			OutCn = Coefficients.YawMomentCoefficient;
			return true;
		};

	const double YawRateStep = DegreesToRadians(5.0);
	double CnNegativeRate = 0.0;
	double CnPositiveRate = 0.0;

	if (!TestTrue(TEXT("Both yaw-rate perturbations evaluate"),
		TryEvaluateYawCoefficient(-YawRateStep, CnNegativeRate)
		&& TryEvaluateYawCoefficient(YawRateStep, CnPositiveRate)))
	{
		return false;
	}

	const double CnTrim = Trim.AerodynamicCoefficients.YawMomentCoefficient;

	TestTrue(TEXT("Left yaw rate produces a nose-right moment increment"),
		CnNegativeRate > CnTrim);
	TestTrue(TEXT("Right yaw rate produces a nose-left moment increment"),
		CnPositiveRate < CnTrim);

	const double NormalizedRateStep =
		YawRateStep * AeroConfiguration.ReferenceSpanMeters
		/ (2.0 * Trim.AirData.TrueAirspeedMetersPerSecond);
	const double CnR =
		(CnPositiveRate - CnNegativeRate) / (2.0 * NormalizedRateStep);

	AddInfo(FString::Printf(
		TEXT("60 kt power-off glide: Cn_r = %+.6f (normalized yaw rate)"),
		CnR));

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlideRollDampingTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlideRollDamping",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152GlideRollDampingTest::RunTest(const FString& Parameters)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration, PropulsionConfiguration, Atmosphere))
	{
		AddError(TEXT("Failed to create roll damping test inputs."));
		return false;
	}

	FAircraftMassProperties MassProperties =
		AircraftConfiguration.DevelopmentMassPropertiesEstimate;
	MassProperties.MassKilograms =
		AircraftConfiguration.Performance.ReferenceMassKilograms;

	const auto& AeroConfiguration =
		AircraftConfiguration.DevelopmentAerodynamicEstimate;

	FFixedThrottleFlightPathRequest Request{};
	Request.TrueAirspeedMetersPerSecond = 60.0 * MetersPerSecondPerKnot;
	Request.FixedThrottle = 0.0;
	Request.InitialAngleOfAttackRadians = DegreesToRadians(8.0);

	FSteadyFlightTrimResult Trim{};
	if (!TestTrue(TEXT("Power-off glide trim converges at 60 kt TAS"),
		FFixedThrottleFlightPathSolver::TrySolve(
			AeroConfiguration, PropulsionConfiguration,
			MassProperties, Atmosphere, Request, Trim)))
	{
		return false;
	}

	FAerodynamicModel AeroModel{};
	if (!TestTrue(TEXT("Aerodynamic configuration is accepted"),
		AeroModel.SetConfiguration(AeroConfiguration)))
	{
		return false;
	}

	const auto TryEvaluateRollCoefficient =
		[&](double RollRate, double& OutCl)
		{
			FBodyForcesAndMoments Loads{};
			FAerodynamicCoefficients Coefficients{};

			if (!AeroModel.TryEvaluate(
				Trim.AirData, FVector3{ RollRate, 0.0, 0.0 },
				Trim.ControlSurfaceState, Loads, Coefficients))
			{
				return false;
			}

			OutCl = Coefficients.RollMomentCoefficient;
			return true;
		};

	const double RollRateStep = DegreesToRadians(5.0);
	double ClNegativeRate = 0.0;
	double ClPositiveRate = 0.0;

	if (!TestTrue(TEXT("Both roll-rate perturbations evaluate"),
		TryEvaluateRollCoefficient(-RollRateStep, ClNegativeRate)
		&& TryEvaluateRollCoefficient(RollRateStep, ClPositiveRate)))
	{
		return false;
	}

	const double ClTrim = Trim.AerodynamicCoefficients.RollMomentCoefficient;

	TestTrue(TEXT("Left roll rate produces a right-roll moment increment"),
		ClNegativeRate > ClTrim);
	TestTrue(TEXT("Right roll rate produces a left-roll moment increment"),
		ClPositiveRate < ClTrim);

	const double NormalizedRateStep =
		RollRateStep * AeroConfiguration.ReferenceSpanMeters
		/ (2.0 * Trim.AirData.TrueAirspeedMetersPerSecond);
	const double ClP =
		(ClPositiveRate - ClNegativeRate) / (2.0 * NormalizedRateStep);

	AddInfo(FString::Printf(
		TEXT("60 kt power-off glide: Cl_p = %+.6f (normalized roll rate)"),
		ClP));

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlideSideslipResponseTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlideSideslipResponse",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152GlideSideslipResponseTest::RunTest(const FString& Parameters)
{
	(void)Parameters;

	return RunC152GlideTrimPropagationCase(
		*this, 0.0, 0.0, C152::FlightDynamics::DegreesToRadians(1.0));
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlideTrimControlInitializationTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlideTrimControlInitialization",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152GlideTrimControlInitializationTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	(void)Parameters;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration, PropulsionConfiguration, Atmosphere))
	{
		AddError(TEXT("Failed to create glide trim inputs."));
		return false;
	}

	FAircraftMassProperties MassProperties =
		AircraftConfiguration.DevelopmentMassPropertiesEstimate;
	MassProperties.MassKilograms =
		AircraftConfiguration.Performance.ReferenceMassKilograms;

	FFixedThrottleFlightPathRequest Request{};
	Request.TrueAirspeedMetersPerSecond = 60.0 * MetersPerSecondPerKnot;
	Request.FixedThrottle = 0.0;
	Request.InitialAngleOfAttackRadians = DegreesToRadians(8.0);

	FSteadyFlightTrimResult Trim{};
	if (!TestTrue(TEXT("Power-off glide trim converges at 60 kt TAS"),
		FFixedThrottleFlightPathSolver::TrySolve(
			AircraftConfiguration.DevelopmentAerodynamicEstimate,
			PropulsionConfiguration, MassProperties, Atmosphere,
			Request, Trim)))
	{
		return false;
	}

	FC152Simulation Simulation{};
	if (!TestTrue(TEXT("Simulation accepts the trimmed control state"),
		Simulation.TryReset(Trim.AircraftState, Trim.ControlSurfaceState)))
	{
		return false;
	}

	const double TrimElevator = Trim.ControlSurfaceState.ElevatorRad;
	constexpr double Tolerance = 1.0e-12;

	TestTrue(TEXT("Elevator starts at the solved trim angle"),
		std::abs(Simulation.GetControlSurfaceState().ElevatorRad
			- TrimElevator) < Tolerance);

	// Invert the default command-to-elevator mapping.
	const FControlSurfaceLimits Limits{};
	const double ElevatorRange = TrimElevator >= 0.0
		? Limits.ElevatorNoseUpRad
		: Limits.ElevatorNoseDownRad;

	FControlCommand Command{};
	Command.Pitch = TrimElevator / ElevatorRange;
	Command.Throttle = Trim.ControlSurfaceState.Throttle;

	const auto StepCount =
		Simulation.Advance(Command, Simulation.GetFixedDeltaSeconds());

	if (!TestTrue(TEXT("Exactly one control step succeeds"),
		StepCount == 1U && Simulation.WasLastDynamicsStepSuccessful()))
	{
		return false;
	}

	const double ElevatorAfterStep =
		Simulation.GetControlSurfaceState().ElevatorRad;

	AddInfo(FString::Printf(
		TEXT("Glide trim elevator: initial=%+.6f deg, after first step=%+.6f deg"),
		TrimElevator / DegreesToRadians(1.0),
		ElevatorAfterStep / DegreesToRadians(1.0)));

	return TestTrue(TEXT("The trim command holds elevator on the first step"),
		std::abs(ElevatorAfterStep - TrimElevator) < Tolerance);
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlideTrimFirstStepLoadsTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlideTrimFirstStepLoads",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	static bool RunC152GlideTrimFirstStepLoadsCase(
		FAutomationTestBase& Test,
		double SpeedKnots,
		double FixedThrottle,
		bool bPropagateGlide = false)
{
	using namespace C152::FlightDynamics;
	using namespace FixedThrottlePerformanceSweepTestData;

	FC152AircraftConfiguration AircraftConfiguration{};
	FPropulsionModelConfiguration PropulsionConfiguration{};
	FAtmosphereState Atmosphere{};

	if (!TryCreateBaselineInputs(
		AircraftConfiguration, PropulsionConfiguration, Atmosphere))
	{
		Test.AddError(TEXT("Failed to create glide trim inputs."));
		return false;
	}

	const double InitialAltitudeMeters = bPropagateGlide ? 500.0 : 0.0;

	if (bPropagateGlide
		&& !FStandardAtmosphere::TryEvaluate(InitialAltitudeMeters, Atmosphere))
	{
		Test.AddError(TEXT("Failed to evaluate the atmosphere at glide start."));
		return false;
	}

	FAircraftMassProperties MassProperties =
		AircraftConfiguration.DevelopmentMassPropertiesEstimate;
	MassProperties.MassKilograms =
		AircraftConfiguration.Performance.ReferenceMassKilograms;

	FFixedThrottleFlightPathRequest Request{};
	Request.TrueAirspeedMetersPerSecond = SpeedKnots * MetersPerSecondPerKnot;
	Request.FixedThrottle = FixedThrottle;
	Request.InitialAngleOfAttackRadians = DegreesToRadians(8.0);

	FSteadyFlightTrimResult Trim{};
	if (!Test.TestTrue(TEXT("Fixed-throttle trim converges at the requested TAS"),
		FFixedThrottleFlightPathSolver::TrySolve(
			AircraftConfiguration.DevelopmentAerodynamicEstimate,
			PropulsionConfiguration, MassProperties, Atmosphere,
			Request, Trim)))
	{
		return false;
	}

	FC152Simulation Simulation{};
	FPowerplantModelConfiguration PowerplantConfiguration{};
	if (!Test.TestTrue(TEXT("Development powerplant configuration is available"),
		AircraftConfiguration.TryGetDevelopmentPowerplantConfiguration(
			PowerplantConfiguration)))
	{
		return false;
	}

	FC152SimulationConfiguration Dynamics{};
	Dynamics.MassProperties = MassProperties;
	Dynamics.GravityAccelerationNedMetersPerSecondSquared = FVector3{
		0.0, 0.0, Request.GravityAccelerationMetersPerSecondSquared
	};

	// Match the trim solver's sea-level atmosphere and zero wind.
	FEnvironmentConfiguration Environment{};
	Environment.OriginGeopotentialAltitudeMeters = InitialAltitudeMeters;

	FAircraftState InitialState = Trim.AircraftState;
	InitialState.PositionNedMeters = FVector3{ 0.0, 0.0, 0.0 };

	FC152AircraftModelConfiguration AircraftModels{};
	AircraftModels.Aerodynamics =
		AircraftConfiguration.DevelopmentAerodynamicEstimate;
	AircraftModels.Powerplant = PowerplantConfiguration;
	AircraftModels.GroundReaction =
		AircraftConfiguration.DevelopmentGroundReactionEstimate;
	AircraftModels.InitialUsableFuelKilograms = FixedThrottle > 0.0 ? 5.0 : 0.0;
	AircraftModels.GroundPlaneDownMeters = 1000.0;

	if (!Test.TestTrue(TEXT("Built-in simulation models configure successfully"),
		Simulation.SetDynamicsConfiguration(Dynamics)
		&& Simulation.SetEnvironmentConfiguration(Environment)
		&& Simulation.SetAircraftModelConfiguration(AircraftModels)))
	{
		return false;
	}

	if (!Test.TestTrue(TEXT("Simulation resets to the solved trim state"),
		Simulation.TryReset(InitialState, Trim.ControlSurfaceState)))
	{
		return false;
	}

	const FControlSurfaceLimits Limits{};
	const double TrimElevator = Trim.ControlSurfaceState.ElevatorRad;
	const double ElevatorRange = TrimElevator >= 0.0
		? Limits.ElevatorNoseUpRad
		: Limits.ElevatorNoseDownRad;

	FControlCommand Command{};
	Command.Pitch = TrimElevator / ElevatorRange;
	Command.Throttle = Trim.ControlSurfaceState.Throttle;

	const auto StepCount =
		Simulation.Advance(Command, Simulation.GetFixedDeltaSeconds());

	if (!Test.TestTrue(TEXT("One built-in model step succeeds"),
		StepCount == 1U && Simulation.WasLastDynamicsStepSuccessful()))
	{
		return false;
	}

	const auto& Step = Simulation.GetLastAircraftModelStepOutput();
	if (!Test.TestTrue(TEXT("Built-in load output is valid"), Step.bValid))
	{
		return false;
	}

	const double AeroForceError =
		(Step.AerodynamicLoads.ForceBodyNewtons
			- Trim.AerodynamicLoads.ForceBodyNewtons).Norm();
	const double AeroMomentError =
		(Step.AerodynamicLoads.MomentBodyNewtonMeters
			- Trim.AerodynamicLoads.MomentBodyNewtonMeters).Norm();
	const double PropForceError =
		(Step.PowerplantLoads.ForceBodyNewtons
			- Trim.PropulsionLoads.ForceBodyNewtons).Norm();
	const double PropMomentError =
		(Step.PowerplantLoads.MomentBodyNewtonMeters
			- Trim.PropulsionLoads.MomentBodyNewtonMeters).Norm();

	Test.AddInfo(FString::Printf(
		TEXT("Glide first-step load errors: aero force=%.3e N, aero moment=%.3e N*m, propulsion force=%.3e N, propulsion moment=%.3e N*m"),
		AeroForceError, AeroMomentError, PropForceError, PropMomentError));

	constexpr double ForceToleranceNewtons = 1.0e-5;
	constexpr double MomentToleranceNewtonMeters = 1.0e-5;

	Test.TestTrue(TEXT("Aerodynamic force matches trim"),
		AeroForceError < ForceToleranceNewtons);
	Test.TestTrue(TEXT("Aerodynamic moment matches trim"),
		AeroMomentError < MomentToleranceNewtonMeters);
	Test.TestTrue(TEXT("Powerplant force matches trim"),
		PropForceError < ForceToleranceNewtons);
	Test.TestTrue(TEXT("Powerplant moment matches trim"),
		PropMomentError < MomentToleranceNewtonMeters);
	Test.TestTrue(TEXT("No ground reaction acts at the initial trim state"),
		Step.GroundReactionLoads.ForceBodyNewtons.Norm() < ForceToleranceNewtons
		&& Step.GroundReactionLoads.MomentBodyNewtonMeters.Norm()
		< MomentToleranceNewtonMeters);
	if (FixedThrottle > 0.0)
	{
		const double TrimThrust = Trim.Propulsion.ThrustNewtons;
		const double StepThrust = Step.Powerplant.Propulsion.ThrustNewtons;
		const double FuelConsumed = Step.Powerplant.Fuel.TotalFuelConsumedKilograms;

		Test.AddInfo(FString::Printf(
			TEXT("Powered first step: trim thrust=%.3f N, simulation thrust=%.3f N, fuel consumed=%.6e kg"),
			TrimThrust, StepThrust, FuelConsumed));

		Test.TestTrue(TEXT("Both the trim and simulation produce positive thrust"),
			TrimThrust > 0.0 && StepThrust > 0.0);
		Test.TestTrue(TEXT("The powerplant consumes fuel during the first step"),
			FuelConsumed > 0.0);
	}

	if (bPropagateGlide)
	{
		constexpr int TotalSteps = 600;
		const double Dt = Simulation.GetFixedDeltaSeconds();

		double MaxTasDrift = 0.0;
		double MaxAlphaDrift = 0.0;
		double MaxPitchRate = 0.0;

		for (int CompletedSteps = 1; CompletedSteps <= TotalSteps; ++CompletedSteps)
		{
			if (CompletedSteps > 1
				&& (Simulation.Advance(Command, Dt) != 1U
					|| !Simulation.WasLastDynamicsStepSuccessful()))
			{
				Test.AddError(FString::Printf(
					TEXT("Built-in glide step %d failed."), CompletedSteps));
				return false;
			}

			FAtmosphereState CurrentAtmosphere{};
			FAirData CurrentAirData{};
			if (!Simulation.TryGetEnvironmentSample(CurrentAtmosphere, CurrentAirData)
				|| !CurrentAirData.bFlowAnglesValid)
			{
				Test.AddError(TEXT("Failed to sample the propagated glide state."));
				return false;
			}

			MaxTasDrift = std::max(MaxTasDrift, std::abs(
				CurrentAirData.TrueAirspeedMetersPerSecond
				- Trim.AirData.TrueAirspeedMetersPerSecond));
			MaxAlphaDrift = std::max(MaxAlphaDrift, std::abs(
				CurrentAirData.AngleOfAttackRadians - Trim.AngleOfAttackRadians));
			MaxPitchRate = std::max(MaxPitchRate, std::abs(
				Simulation.GetAircraftState().AngularRateBodyRadiansPerSecond.Y));
		}

		Test.AddInfo(FString::Printf(
			TEXT("Built-in glide: duration=%.3f s, descent=%.3f m, max dTAS=%.3e m/s, max dAlpha=%.3e rad, max |q|=%.3e rad/s"),
			TotalSteps * Dt,
			Simulation.GetAircraftState().PositionNedMeters.Z,
			MaxTasDrift, MaxAlphaDrift, MaxPitchRate));

		Test.TestTrue(TEXT("The aircraft descends during the power-off glide"),
			Simulation.GetAircraftState().PositionNedMeters.Z > 0.0);
		Test.TestTrue(TEXT("TAS stays near the initial trim"),
			MaxTasDrift < 0.05);
		Test.TestTrue(TEXT("Angle of attack stays near the initial trim"),
			MaxAlphaDrift < 1.0e-3);
		Test.TestTrue(TEXT("Pitch rate stays small during the glide"),
			MaxPitchRate < 1.0e-3);
	}

	return true;
}

bool FC152GlideTrimFirstStepLoadsTest::RunTest(const FString& Parameters)
{
	(void)Parameters;
	return RunC152GlideTrimFirstStepLoadsCase(*this, 60.0, 0.0);
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152PoweredTrimFirstStepLoadsTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.PoweredTrimFirstStepLoads",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152PoweredTrimFirstStepLoadsTest::RunTest(const FString& Parameters)
{
	(void)Parameters;
	return RunC152GlideTrimFirstStepLoadsCase(*this, 65.0, 0.35);
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152TrimResetRejectsInvalidControlsTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.TrimResetRejectsInvalidControls",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152TrimResetRejectsInvalidControlsTest::RunTest(
		const FString& Parameters)
{
	using namespace C152::FlightDynamics;
	(void)Parameters;

	FC152Simulation Simulation{};

	FAircraftState InitialState{};
	InitialState.PositionNedMeters = FVector3{ 100.0, 20.0, -500.0 };
	InitialState.VelocityBodyMetersPerSecond = FVector3{ 30.0, 0.0, 2.0 };

	FControlSurfaceState InitialControls{};
	InitialControls.ElevatorRad = DegreesToRadians(3.0);
	InitialControls.Throttle = 0.25;

	if (!TestTrue(TEXT("A valid initial state is accepted"),
		Simulation.TryReset(InitialState, InitialControls)))
	{
		return false;
	}

	// Leave a partial step in the clock before attempting the invalid reset.
	const double Dt = Simulation.GetFixedDeltaSeconds();
	if (!TestTrue(TEXT("Half a fixed step does not advance the simulation"),
		Simulation.Advance(FControlCommand{}, 0.5 * Dt) == 0U))
	{
		return false;
	}

	// Take copies so the expected values cannot change with the simulation.
	const FAircraftState BeforeState = Simulation.GetAircraftState();
	const FControlSurfaceState BeforeControls =
		Simulation.GetControlSurfaceState();

	FAircraftState ReplacementState = BeforeState;
	ReplacementState.PositionNedMeters = FVector3{ 900.0, 0.0, -100.0 };
	ReplacementState.VelocityBodyMetersPerSecond = FVector3{ 40.0, 0.0, 0.0 };

	const FControlSurfaceLimits Limits{};
	FControlSurfaceState InvalidControls = BeforeControls;
	InvalidControls.ElevatorRad =
		Limits.ElevatorNoseUpRad + DegreesToRadians(1.0);
	InvalidControls.Throttle = 0.75;

	TestFalse(TEXT("Reset rejects an elevator angle above its limit"),
		Simulation.TryReset(ReplacementState, InvalidControls));

	const auto& AfterState = Simulation.GetAircraftState();
	const auto& AfterControls = Simulation.GetControlSurfaceState();

	TestTrue(TEXT("Rejected reset preserves aircraft position"),
		(AfterState.PositionNedMeters - BeforeState.PositionNedMeters)
		.Norm() == 0.0);
	TestTrue(TEXT("Rejected reset preserves body velocity"),
		(AfterState.VelocityBodyMetersPerSecond
			- BeforeState.VelocityBodyMetersPerSecond).Norm() == 0.0);
	TestTrue(TEXT("Rejected reset preserves elevator and throttle"),
		AfterControls.ElevatorRad == BeforeControls.ElevatorRad
		&& AfterControls.Throttle == BeforeControls.Throttle);

	// 0.5 + 0.75 steps crosses one tick only if the earlier time survived.
	return TestTrue(TEXT("Rejected reset preserves the fixed-step clock"),
		Simulation.Advance(FControlCommand{}, 0.75 * Dt) == 1U);
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FC152GlideTrimBuiltInPropagationTest,
	"C152FlightSim.FlightDynamics.FixedThrottleSweep.GlideTrimBuiltInPropagation",
	EAutomationTestFlags::EditorContext
	| EAutomationTestFlags::EngineFilter)

	bool FC152GlideTrimBuiltInPropagationTest::RunTest(const FString& Parameters)
{
	(void)Parameters;
	return RunC152GlideTrimFirstStepLoadsCase(*this, 60.0, 0.0, true);
}
#endif