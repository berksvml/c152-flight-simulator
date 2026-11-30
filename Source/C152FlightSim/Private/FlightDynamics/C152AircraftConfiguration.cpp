#include "FlightDynamics/C152AircraftConfiguration.h"

#include <cmath>

namespace C152AircraftConfigurationConstants
{
	constexpr double MinimumPositiveValue =
		1.0e-12;

	constexpr double KilogramsPerPound =
		0.45359237;

	constexpr double MetersPerInch =
		0.0254;

	constexpr double MetersPerFoot =
		0.3048;

	constexpr double SquareMetersPerSquareFoot =
		0.09290304;

	constexpr double WattsPerMechanicalHorsepower =
		745.6998715822702;

	constexpr double TwoPiRadians =
		6.28318530717958647692;

	constexpr double SecondsPerMinute =
		60.0;

	constexpr double StandardGravityMetersPerSecondSquared =
		9.80665;

	constexpr double StandardSeaLevelDensityKilogramsPerCubicMeter =
		1.225;

	constexpr double DevelopmentStallTransitionDegrees =
		2.0;

	constexpr double DevelopmentPostStallLiftSlopePerRadian =
		-1.0;

	constexpr double RevolutionsPerMinuteToRadiansPerSecond(
		const double RevolutionsPerMinute)
	{
		return RevolutionsPerMinute
			* TwoPiRadians
			/ SecondsPerMinute;
	}

	constexpr double SecondsPerHour =
		3600.0;

	constexpr double MetersPerSecondPerKnot = 1852.0 / SecondsPerHour;

	constexpr double FeetPerMinuteToMetersPerSecond(
		const double FeerPerMinute)
	{
		return FeerPerMinute * MetersPerFoot / SecondsPerMinute;
	}

	constexpr double FuelWeightPoundsPerUsGallon =
		6.0;

	constexpr double StandardUsableFuelGallons =
		24.5;

	constexpr double ReferenceCruisePowerFraction =
		0.75;

	constexpr double ReferenceCruiseFuelFlowGallonsPerHour =
		6.1;

	constexpr double UsGallonsPerHourToKilogramsPerSecond(
		const double GallonsPerHour)
	{
		return GallonsPerHour
			* FuelWeightPoundsPerUsGallon
			* KilogramsPerPound
			/ SecondsPerHour;
	}

	constexpr double C152WheelbaseMeters =
		58.0 * MetersPerInch;

	constexpr double C152MainGearTrackMeters =
		(7.0 * 12.0 + 7.25) * MetersPerInch;

	// Development estimates, not manufacturer-published geometry.
	constexpr double DevelopmentMainGearAftOffsetMeters =
		9.0 * MetersPerInch;

	constexpr double DevelopmentGroundContactVerticalOffsetMeters =
		1.0;

	constexpr double DevelopmentGroundSpringStiffnessNewtonsPerMeter =
		100000.0;

	constexpr double DevelopmentGroundDampingNewtonsSecondPerMeter =
		5000.0;

	constexpr double DevelopmentRollingResistanceCoefficient =
		0.02;

	constexpr double DevelopmentMaximumBrakingFrictionCoefficient =
		0.50;

	constexpr double DevelopmentFrictionTransitionSpeedMetersPerSecond =
		1.0;

	constexpr double
		DevelopmentMaximumPostStallDragCoefficientIncrement =
		1.0;

	constexpr double
		DevelopmentPoweredZeroLiftDragCoefficient =
		0.03146;

	constexpr double
		DevelopmentPowerOffDragCoefficientIncrement =
		0.01274;

	constexpr double
		DevelopmentStaticPropellerProfileEfficiency =
		0.53376;
}

namespace C152::FlightDynamics
{
	bool FC152GeometryReference::IsValid() const
	{
		const bool bValuesAreFinite =
			std::isfinite(ReferenceWingAreaSquareMeters)
			&& std::isfinite(ReferenceWingSpanMeters);

		if (!bValuesAreFinite)
		{
			return false;
		}

		return ReferenceWingAreaSquareMeters
				> C152AircraftConfigurationConstants::
			MinimumPositiveValue
			&& ReferenceWingSpanMeters
				> C152AircraftConfigurationConstants::
			MinimumPositiveValue;
	}

	double FC152GeometryReference::
		GetEquivalentRectangularChordMeters() const
	{
		if (!IsValid())
		{
			return 0.0;
		}

		return ReferenceWingAreaSquareMeters
			/ ReferenceWingSpanMeters;
	}

	double FC152GeometryReference::GetAspectRatio() const
	{
		if (!IsValid())
		{
			return 0.0;
		}

		return ReferenceWingSpanMeters
			* ReferenceWingSpanMeters
			/ ReferenceWingAreaSquareMeters;
	}

	bool FC152MassAndBalanceLimits::IsValid() const
	{
		const bool bValuesAreFinite =
			std::isfinite(MaximumTakeoffMassKilograms)
			&& std::isfinite(MaximumRampMassKilograms)
			&& std::isfinite(LightMassBreakPointKilograms)
			&& std::isfinite(
				ForwardLimitAtOrBelowLightMassMetersAftOfDatum)
			&& std::isfinite(
				ForwardLimitAtMaximumMassMetersAftOfDatum)
			&& std::isfinite(
				AftLimitMetersAftOfDatum);

		if (!bValuesAreFinite)
		{
			return false;
		}

		constexpr double MinimumAllowedPositiveValue =
			C152AircraftConfigurationConstants::
			MinimumPositiveValue;

		if (MaximumTakeoffMassKilograms
			<= MinimumAllowedPositiveValue
			|| MaximumRampMassKilograms
			< MaximumTakeoffMassKilograms
			|| LightMassBreakPointKilograms
			<= MinimumAllowedPositiveValue
			|| LightMassBreakPointKilograms
			>= MaximumTakeoffMassKilograms)
		{
			return false;
		}

		if (ForwardLimitAtOrBelowLightMassMetersAftOfDatum
			<= MinimumAllowedPositiveValue
			|| ForwardLimitAtMaximumMassMetersAftOfDatum
			< ForwardLimitAtOrBelowLightMassMetersAftOfDatum
			|| AftLimitMetersAftOfDatum
			< ForwardLimitAtMaximumMassMetersAftOfDatum)
		{
			return false;
		}

		return true;
	}

	bool FC152MassAndBalanceLimits::
		TryGetCenterOfGravityLimits(
			const double MassKilograms,
			double& OutForwardLimitMetersAftOfDatum,
			double& OutAftLimitMetersAftOfDatum) const
	{
		if (!IsValid()
			|| !std::isfinite(MassKilograms)
			|| MassKilograms
			<= C152AircraftConfigurationConstants::
			MinimumPositiveValue
			|| MassKilograms > MaximumTakeoffMassKilograms)
		{
			return false;
		}

		double ForwardLimit =
			ForwardLimitAtOrBelowLightMassMetersAftOfDatum;

		if (MassKilograms > LightMassBreakPointKilograms)
		{
			const double InterpolationRatio =
				(MassKilograms
					- LightMassBreakPointKilograms)
				/ (MaximumTakeoffMassKilograms
					- LightMassBreakPointKilograms);

			ForwardLimit +=
				InterpolationRatio
				* (ForwardLimitAtMaximumMassMetersAftOfDatum
					- ForwardLimitAtOrBelowLightMassMetersAftOfDatum);
		}

		if (!std::isfinite(ForwardLimit))
		{
			return false;
		}

		OutForwardLimitMetersAftOfDatum =
			ForwardLimit;

		OutAftLimitMetersAftOfDatum =
			AftLimitMetersAftOfDatum;

		return true;
	}

	bool FC152MassAndBalanceLimits::
		IsWithinCenterOfGravityEnvelope(
			const double MassKilograms,
			const double CenterOfGravityMetersAftOfDatum) const
	{
		if (!std::isfinite(
			CenterOfGravityMetersAftOfDatum))
		{
			return false;
		}

		double ForwardLimit = 0.0;
		double AftLimit = 0.0;

		if (!TryGetCenterOfGravityLimits(
			MassKilograms,
			ForwardLimit,
			AftLimit))
		{
			return false;
		}

		return CenterOfGravityMetersAftOfDatum
			>= ForwardLimit
			&& CenterOfGravityMetersAftOfDatum
			<= AftLimit;
	}

	bool FC152PropulsionReference::IsValid() const
	{
		const bool bValuesAreFinite =
			std::isfinite(RatedPowerWatts)
			&& std::isfinite(
				RatedEngineSpeedRadiansPerSecond)
			&& std::isfinite(
				MinimumPropellerDiameterMeters)
			&& std::isfinite(
				MaximumPropellerDiameterMeters);

		if (!bValuesAreFinite)
		{
			return false;
		}

		return RatedPowerWatts
			> C152AircraftConfigurationConstants::
			MinimumPositiveValue
			&& RatedEngineSpeedRadiansPerSecond
				> C152AircraftConfigurationConstants::
			MinimumPositiveValue
			&& MinimumPropellerDiameterMeters
				> C152AircraftConfigurationConstants::
			MinimumPositiveValue
			&& MaximumPropellerDiameterMeters
			>= MinimumPropellerDiameterMeters;
	}

	bool FC152PerformanceReference::IsValid() const
	{
		const bool bValuesAreFinite =
			std::isfinite(ReferenceMassKilograms)
			&& std::isfinite(
				FlapsUpPowerOffStallSpeedCalibratedMetersPerSecond)
			&& std::isfinite(
				MaximumGlideSpeedIndicatedMetersPerSecond)
			&& std::isfinite(
				SeaLevelMaximumRateOfClimbSpeedIndicatedMetersPerSecond)
			&& std::isfinite(
				SeaLevelMaximumRateOfClimbMetersPerSecond)
			&& std::isfinite(CruisePressureAltitudeMeters)
			&& std::isfinite(CruisePowerFraction)
			&& std::isfinite(
				CruiseTrueAirspeedMetersPerSecond);

		if (!bValuesAreFinite)
		{
			return false;
		}

		constexpr double MinimumAllowedPositiveValue =
			C152AircraftConfigurationConstants::
			MinimumPositiveValue;

		return ReferenceMassKilograms
			> MinimumAllowedPositiveValue
			&& FlapsUpPowerOffStallSpeedCalibratedMetersPerSecond
			> MinimumAllowedPositiveValue
			&& MaximumGlideSpeedIndicatedMetersPerSecond
			> MinimumAllowedPositiveValue
			&& SeaLevelMaximumRateOfClimbSpeedIndicatedMetersPerSecond
			> MinimumAllowedPositiveValue
			&& SeaLevelMaximumRateOfClimbMetersPerSecond
			> MinimumAllowedPositiveValue
			&& CruisePressureAltitudeMeters
			> MinimumAllowedPositiveValue
			&& CruisePowerFraction
			> MinimumAllowedPositiveValue
			&& CruisePowerFraction <= 1.0
			&& CruiseTrueAirspeedMetersPerSecond
			> MinimumAllowedPositiveValue;
	}

	bool FC152AircraftConfiguration::
		TryGetDevelopmentPowerplantConfiguration(
			FPowerplantModelConfiguration&
			OutPowerplantConfiguration) const
	{
		if (!DevelopmentPropulsionEstimate.IsValid()
			|| !DevelopmentFuelEstimate.IsValid())
		{
			return false;
		}

		FPowerplantModelConfiguration PowerplantConfiguration{};

		PowerplantConfiguration.Propulsion =
			DevelopmentPropulsionEstimate;

		PowerplantConfiguration.Fuel =
			DevelopmentFuelEstimate;

		if (!PowerplantConfiguration.IsValid())
		{
			return false;
		}

		OutPowerplantConfiguration =
			PowerplantConfiguration;

		return true;
	}

	bool FC152AircraftConfiguration::IsValid() const
	{
		return MassAndBalance.IsValid()
			&& Geometry.IsValid()
			&& Propulsion.IsValid()
			&& Performance.IsValid()
			&& DevelopmentMassPropertiesEstimate.IsValid()
			&& DevelopmentAerodynamicEstimate.IsValid()
			&& DevelopmentPropulsionEstimate.IsValid()
			&& DevelopmentFuelEstimate.IsValid()
			&& DevelopmentGroundReactionEstimate.IsValid();
	}

	FC152AircraftConfiguration
		FC152AircraftConfiguration::Create1979Model152()
	{
		FC152AircraftConfiguration Configuration{};

		// FAA TCDS 3A19, Model 152.

		// Cessna 1979 Model 152 Information Manual, Figure 1-1.
		// Wing area: 159.5 ft^2.
		// Span: 33 ft 4 in with conical-camber wing tips and strobes.
		Configuration.Geometry.ReferenceWingAreaSquareMeters =
			159.5
			* C152AircraftConfigurationConstants::
			SquareMetersPerSquareFoot;

		Configuration.Geometry.ReferenceWingSpanMeters =
			(33.0 + 4.0 / 12.0)
			* C152AircraftConfigurationConstants::
			MetersPerFoot;

		// Initial longitudinal aerodynamic development estimate.
//
// The drag polar is derived approximately from the published
// maximum-glide condition:
// - 60 KCAS
// - maximum takeoff mass
// - ISA sea-level density
// - approximately 16 NM horizontal distance per 10,000 ft
//
// The resulting engine-out polar includes the influence of a
// windmilling propeller and is not treated as a powered-flight
// manufacturer polar.
//
// Lift, stability, damping, and elevator derivatives below are
// initial engineering estimates. They must later be calibrated
// against trim, stall, climb, and flight-test reference data.

		FAerodynamicModelConfiguration& Aerodynamics =
			Configuration.DevelopmentAerodynamicEstimate;

		Aerodynamics.WingAreaSquareMeters =
			Configuration.Geometry.ReferenceWingAreaSquareMeters;

		Aerodynamics.ReferenceChordMeters =
			Configuration.Geometry
			.GetEquivalentRectangularChordMeters();

		Aerodynamics.ReferenceSpanMeters =
			Configuration.Geometry.ReferenceWingSpanMeters;

		Aerodynamics.LiftCoefficientAtZeroAlpha =
			0.25;

		Aerodynamics.LiftCurveSlopePerRadian =
			4.8;

		// Positive elevator state represents a nose-up command.
		// The direct lift contribution is negative because additional
		// tail downforce reduces total aircraft lift.
		Aerodynamics.LiftCoefficientPerElevatorRadian =
			-0.30;

		Aerodynamics.ZeroLiftDragCoefficient =
			C152AircraftConfigurationConstants::
			DevelopmentPoweredZeroLiftDragCoefficient;

		Aerodynamics.PowerOffDragCoefficientIncrement =
			C152AircraftConfigurationConstants::
			DevelopmentPowerOffDragCoefficientIncrement;

		Aerodynamics.InducedDragFactor =
			0.0599;

		Aerodynamics.PitchMomentCoefficientAtZeroAlpha =
			0.05;

		// Negative value provides longitudinal static stability.
		Aerodynamics.PitchMomentSlopePerRadian =
			-0.80;

		// Negative value opposes pitch rate.
		Aerodynamics.PitchDampingDerivative =
			-12.0;

		// Positive elevator state produces a nose-up pitching moment.
		Aerodynamics.PitchMomentPerElevatorRadian =
			1.10;

		// Initial lateral-directional engineering estimates.
//
// Positive beta corresponds to positive body-Y air-relative
// velocity. Positive aileron is a right-roll command and positive
// rudder is a nose-right command.
//
// These derivatives are development values and must later be
// calibrated against handling-quality and flight-test data.

		Aerodynamics.SideForceSlopePerSideslipRadian =
			-0.45;

		Aerodynamics.SideForceRollRateDerivative =
			0.0;

		Aerodynamics.SideForceYawRateDerivative =
			0.20;

		Aerodynamics.SideForcePerAileronRadian =
			0.0;

		Aerodynamics.SideForcePerRudderRadian =
			-0.25;

		Aerodynamics.RollMomentSlopePerSideslipRadian =
			-0.08;

		Aerodynamics.RollDampingDerivative =
			-0.50;

		Aerodynamics.RollYawRateDerivative =
			0.12;

		Aerodynamics.RollMomentPerAileronRadian =
			0.15;

		Aerodynamics.RollMomentPerRudderRadian =
			0.02;

		Aerodynamics.YawMomentSlopePerSideslipRadian =
			0.12;

		Aerodynamics.YawRollRateDerivative =
			-0.04;

		Aerodynamics.YawDampingDerivative =
			-0.25;

		Aerodynamics.YawMomentPerAileronRadian =
			-0.02;

		Aerodynamics.YawMomentPerRudderRadian =
			0.15;
		// Development estimate based on the simplified Cessna 152
		// model documented by Krawczyk et al. (2024),
		// Aerospace 11(10), 830, Table 3.
		// DOI: 10.3390/aerospace11100830
		//
		// The paper assumes uniform component mass distributions.
		// These values are not measured or manufacturer-published
		// Cessna 152 mass properties.

		Configuration.DevelopmentMassPropertiesEstimate.MassKilograms =
			650.0;

		Configuration.DevelopmentMassPropertiesEstimate
			.InertiaXxKilogramMetersSquared =
			1420.9;

		Configuration.DevelopmentMassPropertiesEstimate
			.InertiaYyKilogramMetersSquared =
			4067.5;

		Configuration.DevelopmentMassPropertiesEstimate
			.InertiaZzKilogramMetersSquared =
			4786.0;

		// The simplified symmetric reference model does not provide
		// a non-zero XZ product of inertia.
		Configuration.DevelopmentMassPropertiesEstimate
			.ProductOfInertiaXzKilogramMetersSquared =
			0.0;

		// FAA TCDS 3A19, Model 152.

		Configuration.MassAndBalance
			.MaximumTakeoffMassKilograms =
			1670.0
			* C152AircraftConfigurationConstants::
			KilogramsPerPound;

		Configuration.MassAndBalance
			.MaximumRampMassKilograms =
			1675.0
			* C152AircraftConfigurationConstants::
			KilogramsPerPound;

		Configuration.MassAndBalance
			.LightMassBreakPointKilograms =
			1350.0
			* C152AircraftConfigurationConstants::
			KilogramsPerPound;

		Configuration.MassAndBalance
			.ForwardLimitAtOrBelowLightMassMetersAftOfDatum =
			31.0
			* C152AircraftConfigurationConstants::
			MetersPerInch;

		Configuration.MassAndBalance
			.ForwardLimitAtMaximumMassMetersAftOfDatum =
			32.65
			* C152AircraftConfigurationConstants::
			MetersPerInch;

		Configuration.MassAndBalance
			.AftLimitMetersAftOfDatum =
			36.5
			* C152AircraftConfigurationConstants::
			MetersPerInch;

		FC152PerformanceReference& Performance =
			Configuration.Performance;

		// Cessna 1979 Model 152 POH, Figure 5-3.
		// Power off, flaps up, 1670 lb, most rearward C.G.
		Performance.ReferenceMassKilograms =
			Configuration.MassAndBalance
			.MaximumTakeoffMassKilograms;

		Performance
			.FlapsUpPowerOffStallSpeedCalibratedMetersPerSecond =
			48.0
			* C152AircraftConfigurationConstants::
			MetersPerSecondPerKnot;

		// Cessna 1979 Model 152 POH, Section 3.
		Performance.MaximumGlideSpeedIndicatedMetersPerSecond =
			60.0
			* C152AircraftConfigurationConstants::
			MetersPerSecondPerKnot;

		// Cessna 1979 Model 152 POH, Figure 5-6.
		// Sea level, standard temperature, flaps up,
		// full throttle, 1670 lb.
		Performance
			.SeaLevelMaximumRateOfClimbSpeedIndicatedMetersPerSecond =
			67.0
			* C152AircraftConfigurationConstants::
			MetersPerSecondPerKnot;

		Performance.SeaLevelMaximumRateOfClimbMetersPerSecond =
			C152AircraftConfigurationConstants::
			FeetPerMinuteToMetersPerSecond(715.0);

		// Cessna 1979 Model 152 POH, cruise performance.
		// 8000 ft pressure altitude, 75 percent power,
		// standard temperature, 1670 lb.
		Performance.CruisePressureAltitudeMeters =
			8000.0
			* C152AircraftConfigurationConstants::
			MetersPerFoot;

		Performance.CruisePowerFraction = 0.75;

		Performance.CruiseTrueAirspeedMetersPerSecond =
			107.0
			* C152AircraftConfigurationConstants::
			MetersPerSecondPerKnot;

		// The flaps-up maximum lift coefficient is derived from the
// published 48 KCAS power-off stall speed at 1670 lb.
//
// This is an aircraft-level calibration target. The current
// nonlinear model applies it to the baseline wing/body lift
// curve before the direct elevator lift contribution.
		const double PublishedStallDynamicPressurePascals =
			0.5
			* C152AircraftConfigurationConstants::
			StandardSeaLevelDensityKilogramsPerCubicMeter
			* Performance
			.FlapsUpPowerOffStallSpeedCalibratedMetersPerSecond
			* Performance
			.FlapsUpPowerOffStallSpeedCalibratedMetersPerSecond;

		Aerodynamics.bEnableNonlinearLift = true;

		Aerodynamics.MaximumLiftCoefficient =
			Performance.ReferenceMassKilograms
			* C152AircraftConfigurationConstants::
			StandardGravityMetersPerSecondSquared
			/ (PublishedStallDynamicPressurePascals
				* Aerodynamics.WingAreaSquareMeters);

		Aerodynamics.StallTransitionWidthRadians =
			DegreesToRadians(
				C152AircraftConfigurationConstants::
				DevelopmentStallTransitionDegrees);

		Aerodynamics.PostStallLiftSlopePerRadian =
			C152AircraftConfigurationConstants::
			DevelopmentPostStallLiftSlopePerRadian;

		// Development post-stall drag estimate. This is not
		// manufacturer-published C152 data and will be calibrated
		// during performance validation.
		Aerodynamics.bEnablePostStallDrag = true;

		Aerodynamics.MaximumPostStallDragCoefficientIncrement =
			C152AircraftConfigurationConstants::
			DevelopmentMaximumPostStallDragCoefficientIncrement;

		// Lycoming O-235-L2C reference rating.
		Configuration.Propulsion.RatedPowerWatts =
			110.0
			* C152AircraftConfigurationConstants::
			WattsPerMechanicalHorsepower;

		Configuration.Propulsion
			.RatedEngineSpeedRadiansPerSecond =
			C152AircraftConfigurationConstants::
			RevolutionsPerMinuteToRadiansPerSecond(
				2550.0);

		Configuration.Propulsion
			.MinimumPropellerDiameterMeters =
			67.5
			* C152AircraftConfigurationConstants::
			MetersPerInch;

		Configuration.Propulsion
			.MaximumPropellerDiameterMeters =
			69.0
			* C152AircraftConfigurationConstants::
			MetersPerInch;

		FPropulsionModelConfiguration& PropulsionEstimate =
			Configuration.DevelopmentPropulsionEstimate;

		PropulsionEstimate.RatedPowerWatts =
			Configuration.Propulsion.RatedPowerWatts;

		PropulsionEstimate.PropellerDiameterMeters =
			0.5
			* (Configuration.Propulsion
				.MinimumPropellerDiameterMeters
				+ Configuration.Propulsion
				.MaximumPropellerDiameterMeters);

		PropulsionEstimate.PropellerProfileEfficiency =
			0.80;

		PropulsionEstimate
			.bEnableAirspeedDependentProfileEfficiency =
			true;

		PropulsionEstimate.StaticPropellerProfileEfficiency =
			C152AircraftConfigurationConstants::
			DevelopmentStaticPropellerProfileEfficiency;

		PropulsionEstimate
			.ProfileEfficiencyReferenceAirspeedMetersPerSecond =
			Configuration.Performance
			.CruiseTrueAirspeedMetersPerSecond;

		PropulsionEstimate
			.SeaLevelDensityKilogramsPerCubicMeter =
			C152AircraftConfigurationConstants::
			StandardSeaLevelDensityKilogramsPerCubicMeter;

		FFuelModelConfiguration& FuelEstimate =
			Configuration.DevelopmentFuelEstimate;

		FuelEstimate.UsableFuelCapacityKilograms =
			C152AircraftConfigurationConstants::
			StandardUsableFuelGallons
			* C152AircraftConfigurationConstants::
			FuelWeightPoundsPerUsGallon
			* C152AircraftConfigurationConstants::
			KilogramsPerPound;

		const double EstimatedRatedPowerFuelFlowGallonsPerHour =
			C152AircraftConfigurationConstants::
			ReferenceCruiseFuelFlowGallonsPerHour
			/ C152AircraftConfigurationConstants::
			ReferenceCruisePowerFraction;

		FuelEstimate.FuelFlowAtRatedPowerKilogramsPerSecond =
			C152AircraftConfigurationConstants::
			UsGallonsPerHourToKilogramsPerSecond(
				EstimatedRatedPowerFuelFlowGallonsPerHour);

		// The POH publishes a 58-inch wheelbase and a
// 7-foot 7.25-inch main-gear track.
//
// Contact locations relative to the aircraft CG, spring rates,
// damping, and friction values are development estimates.
// They are not manufacturer-published Cessna 152 parameters.

		auto& GroundReaction =
			Configuration.DevelopmentGroundReactionEstimate;

		GroundReaction.FrictionTransitionSpeedMetersPerSecond =
			C152AircraftConfigurationConstants::
			DevelopmentFrictionTransitionSpeedMetersPerSecond;

		const double NoseGearForwardOffsetMeters =
			C152AircraftConfigurationConstants::
			C152WheelbaseMeters
			- C152AircraftConfigurationConstants::
			DevelopmentMainGearAftOffsetMeters;

		const double MainGearHalfTrackMeters =
			0.5
			* C152AircraftConfigurationConstants::
			C152MainGearTrackMeters;

		const auto ConfigureGroundContact =
			[](FGroundContactPointConfiguration& Contact,
				const FVector3& PositionBodyMeters,
				const double BrakingAuthority)
			{
				Contact.PositionBodyMeters =
					PositionBodyMeters;

				Contact.SpringStiffnessNewtonsPerMeter =
					C152AircraftConfigurationConstants::
					DevelopmentGroundSpringStiffnessNewtonsPerMeter;

				Contact.DampingCoefficientNewtonSecondsPerMeter =
					C152AircraftConfigurationConstants::
					DevelopmentGroundDampingNewtonsSecondPerMeter;

				Contact.RollingResistanceCoefficient =
					C152AircraftConfigurationConstants::
					DevelopmentRollingResistanceCoefficient;

				Contact.MaximumBrakingFrictionCoefficient =
					C152AircraftConfigurationConstants::
					DevelopmentMaximumBrakingFrictionCoefficient;

				Contact.BrakingAuthority =
					BrakingAuthority;
			};

		// Contact 0: nose wheel.
		ConfigureGroundContact(
			GroundReaction.ContactPoints[0],
			FVector3{
				NoseGearForwardOffsetMeters,
				0.0,
				C152AircraftConfigurationConstants::
				DevelopmentGroundContactVerticalOffsetMeters
			},
			0.0);

		// Contact 1: left main wheel.
		ConfigureGroundContact(
			GroundReaction.ContactPoints[1],
			FVector3{
				-C152AircraftConfigurationConstants::
				DevelopmentMainGearAftOffsetMeters,
				-MainGearHalfTrackMeters,
				C152AircraftConfigurationConstants::
				DevelopmentGroundContactVerticalOffsetMeters
			},
			1.0);

		// Contact 2: right main wheel.
		ConfigureGroundContact(
			GroundReaction.ContactPoints[2],
			FVector3{
				-C152AircraftConfigurationConstants::
				DevelopmentMainGearAftOffsetMeters,
				MainGearHalfTrackMeters,
				C152AircraftConfigurationConstants::
				DevelopmentGroundContactVerticalOffsetMeters
			},
			1.0);

		return Configuration;
	}
	
}