// Constitutive parameters of the tissues. Order of magnitude from soft-tissue
// biomechanics literature, adjusted to stay stable at this mesh resolution.
#pragma once
namespace irag {
struct SolidMaterial {
  float young;        // Pa, small-strain modulus
  float poisson;
  float stiffening;   // Fung-type exponential hardening, 2nd-order expansion
  float retardation;  // s, Kelvin-Voigt viscoelastic time constant
  float density;      // kg/m^3
};
constexpr SolidMaterial kMuscle{36e3f, .46f, 1.2f, .0025f, 1060};
constexpr SolidMaterial kFat{14e3f, .47f, .6f, .0045f, 920};
constexpr SolidMaterial kFirm{90e3f, .44f, 1.0f, .0020f, 1100};   // scalp, hands, feet

struct FibreMaterial {
  float passive = 18e3f, active = 160e3f;   // Pa along the fibre
  float shortening = .14f;                   // rest-length reduction at full activation
};
struct SkinMaterial {
  float toe = 260, collagen = 2600;          // N/m below / above the knee strain
  float knee = .14f, rupture = .85f;         // strains
  float bend = 40;                           // N/m
};
}  // namespace irag
