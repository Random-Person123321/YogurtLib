#pragma once
#include <vector>
#include <random>

namespace yogurt {
struct DistanceSensors; // Declared in dt.cpp, here so mcl compiles

struct MCLSettings {
    double sensorTol = 0.75; // How much noise to accecpt from a sensor
    double shortDecay = 0.1; // How fast a short reading decays
    double zHit = 0.75, zShort = 0.1, zMax = 0.05, zRand = 0.1; // How much to trust each explanation whe  sensors are off, TOTAL MUST ADD TO 1
    double minRange = 0.39; // inches (10mm), ignore anything closer to protect consistency
    double maxRange = 59.06; // inches, how far the distance sensors can consistantly read

    double optionalTrust = 0.5; // How much to trust the optional one-way objects (where hitting it will affirm an particle's position, but not hitting it wouldn't punish any particle)

    int particleCount = 300; // Fixed for now, adpative later(200-300 normal and 500 max?)
    double startSpread = 0.2; // inches, how far the particle spread at the start could be

    double driveNoise = 0.05; // Inches of noise per inch driven
};

struct Segment {
    double x1, y1;
    double x2, y2;
};

struct ParticleData {
    double x, y;
    double weight;
};

class FieldMap {
public:
    /**
     * @brief adds the walls to the MCL feild map
     *
     * @param half the distance from the exact center of your field to any inner wall (should be approx ~70.2 in)
     *
     * ### Example Code
     *
     *```cpp
     * void initalize() {
     *   yogurt::FieldMap fieldmap;
     *   fieldMap.addWalls(70.2);
     * }
     * ```

    */
    void addWalls(double half);

    /**
     * @brief adds a box to the MCL feild map
     *
     * @param cx the x position of the center of the box
     * @param cy the y position of the center of the box
     * @param width the width (x) of the box
     * @param depth the depth (y) of the box
     *
     * ### Example Code
     *
     *
     *```cpp
     * void initalize() {
     *   yogurt::FieldMap fieldmap;
     *   fieldMap.addBox(-48.0, - 24.0, 5.61, 5.61);
     * }
     * ```
    */
    void addBox(double cx, double cy, double width, double depth);

    double rayCast(double sensorX, double sensorY, double dirX, double dirY) const;

    const std::vector<Segment>& segment() const;

private:
    std::vector <Segment> fieldMap;

};

struct MCLEstimate {
    double x = 0.0, y = 0.0;
    double spread = 0.0; // inches, small means the clusters agree and we are more confident
};

// Add a one way version for optional stacks that may or may not be there? (confirm if there, does not impact possibility of particle if not)
class MCL { 
public:
    FieldMap fieldMap;
    FieldMap optionalsMap; // One-way -- goals, stacks, cups which we might miss or sometimes miss
    MCLSettings settings;

    MCL(std::vector<DistanceSensors*> sensors) : sensors(sensors) {}

    std::vector<ParticleData> particles;
    void placeParticles(double x, double y);
    void moveParticles(double dx, double dy);

    double scoreReading(double measured, double expected) const;
    bool weighParticles(double headingDeg, const std::vector<double>& readings); // Heading comes from IMUs, where we decide to absolutely trust the heading

    MCLEstimate estimatePose() const; // Return the estimate
private:

    std::vector<DistanceSensors*> sensors;

    std::minstd_rand rng{210}; // small 4 byte random engine, 210E!!!
    std::normal_distribution<double> bell{0.0, 1.0}; // shapes them into a bell curve, center and typical distance from it
};

} // namespace yogurt