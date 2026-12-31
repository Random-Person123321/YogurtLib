#include "yogurtlib/dt/dt.hpp"
#include "yogurtlib/mcl.hpp"
#include "yogurtlib/misc.hpp"

using namespace yogurt;

void Drivetrain::setDistancesOffsets(DistanceSensors& distance, double xOffset, double yOffset) {
    distance.xOffset = xOffset;
    distance.yOffset = yOffset;
}

void MCL::placeParticles(double x, double y) { // Place cloud particles at the start where robot is
    particles.clear();
    for (int i = 0; i < settings.particleCount; i++) {
        double px = x + bell(rng) * settings.startSpread; // Add particles at start of initializing
        double py = y + bell(rng) * settings.startSpread; // Randomly spread out based on factor generated
        particles.push_back(ParticleData{px, py, 1.0 / settings.particleCount});
    }
}

void MCL::moveParticles(double dx, double dy) { // Update particles positions with random noise
    double noise = settings.driveNoise * std::hypot(dx, dy);
    for (auto& p : particles) {
        p.x += dx + bell(rng) * noise; // deltas already carry direction
        p.y += dy + bell(rng) * noise; // the random number generater adds noise (+,-)
    }
}

// Remember to deal with PROS_ERR seperately and not treat it as blank as it converts to INT_MAX

double MCL::scoreReading(double measured, double expected) const {
    const MCLSettings&s = settings; // z values are starting guesses for the probability(from probabilistic robotics)
    if (expected < 0.0) return s.zRand / s.maxRange; // The probability of a random hit along the entire range(zRand is total dedicated for random)

    expected = std::min(expected, s.maxRange); // limit what the sensor can theoretically see to its max range
    bool isMax = measured > s.maxRange;
    if (isMax) measured = s.maxRange; // Since beyond the range it becomes inconsistent, assume we read the maximum

    // Hit, the part of the probability that the sensor roughly read what it was supposed to
    double error = measured - expected;
    // The gausian distribution
    double pHit = std::exp(-(error * error) / (2.0 * s.sensorTol * s.sensorTol))   / (s.sensorTol * std::sqrt(2.0 * M_PI));

    // Short, hit something in the way that was not on the map
    double pShort = 0.0;
    if (measured <= expected && expected > 0.0) {
        pShort = s.shortDecay * std::exp(-s.shortDecay * measured) / (1.0 - std::exp(-s.shortDecay * expected));
    }

    // Max & Random, if the read value is blank or the small chance it is a garbage value
    double pMax = isMax ? 1.0 : 0.0; // Yes or no
    double pRand = isMax ? 0.0 : 1.0 / s.maxRange;


    return s.zHit * pHit + s.zMax * pMax + s.zShort * pShort + s.zRand * pRand;
}

bool MCL::weighParticles(double headingDeg, const std::vector<double>& readings) {
    // Heading comes from IMU fusion where every particle has the same heading
    std::vector<Beam> beams;
    std::vector<double> measured;

    for (int i = 0; i < sensors.size() && i < readings.size(); i++) {
        if (!std::isfinite(readings[i]) || readings[i] < settings.minRange) continue; // Skip bad readings
        const DistanceSensors&s = *sensors[i];
        beams.push_back(beamPos(headingDeg, s.xOffset, s.yOffset, s.mountAngleDeg)); // Pair each beam with its valid reading
        measured.push_back(readings[i]);
    }
    if (beams.empty()) return false;

    double total = 0.0;

    for (auto& p : particles) {
        for (int i = 0; i < beams.size(); i++) { // from valid distance sensors
            const Beam& b = beams[i];
            double sensorX = p.x + b.xOffset, sensorY = p.y + b.yOffset;

            double wall = fieldMap.rayCast(sensorX, sensorY, b.dirX, b.dirY);
            double score = scoreReading(measured[i], wall);

            // One-way: optional elements on the field
            double optional = optionalsMap.rayCast(sensorX, sensorY, b.dirX, b.dirY);
            if (optional > 0.0 && optional < wall) { // Only if is in front of sensor and hits sooner than the walls(or certain objects)
                score = std::max(score, settings.optionalTrust * scoreReading(measured[i], optional));
            }
            p.weight *= score;
        }
        total += p.weight;
    }
    if (total <= 0.0) {
        for (auto& p : particles) p.weight = 1.0 / particles.size();
        return false; // Means nothing meaningful, rely on odometry
    }

    for (auto& p : particles) p.weight /= total;
    return true; // Means updated weighs
}

MCLEstimate MCL::estimatePose() const {
    
}

