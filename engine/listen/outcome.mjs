// The same gates as the picture: farther than 25 m is a miss, faster than 2 m/s is a hard hit.

const MISS_M = 25;
const HARD_VZ = 2;
const GROUND_M = 0.5;

function num(value) {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

export function sampleFromLine(line) {
  if (!line) return null;
  let raw;
  try {
    raw = JSON.parse(line);
  } catch {
    return null;
  }
  const sample = {};
  for (const key of ["t", "x", "y", "z", "vz", "fuel", "padX", "padY"]) {
    const value = num(raw[key]);
    if (value === null) return null;
    sample[key] = value;
  }
  return sample;
}

export function summarize(last, ground) {
  const point = ground ?? last;
  if (!point) {
    return {
      flight_s: null,
      end_x: null,
      end_y: null,
      end_z: null,
      end_vz: null,
      end_fuel_kg: null,
      miss_m: null,
      touch: "air",
    };
  }
  const miss = Math.hypot(point.x - point.padX, point.y - point.padY);
  let touch = "air";
  if (ground) {
    const speed = Math.abs(ground.vz);
    if (speed <= HARD_VZ && miss <= MISS_M) touch = "soft";
    else if (speed > HARD_VZ) touch = "hard";
    else touch = "place";
  }
  return {
    flight_s: last ? last.t : point.t,
    end_x: point.x,
    end_y: point.y,
    end_z: point.z,
    end_vz: point.vz,
    end_fuel_kg: point.fuel,
    miss_m: miss,
    touch,
  };
}
