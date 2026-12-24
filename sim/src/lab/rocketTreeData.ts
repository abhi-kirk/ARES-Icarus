import type { SceneId } from "../scenes/types";
import type { BasicEvent, FaultNode, GateNode, MishapRef } from "./faultTree";

export const TREE_TITLE = "Reusable methalox booster and engine";
export const TOP_EVENT_NAME = "Loss of Mission / Landing (LOV)";

function mishap(launchTag: string, mission: string, url: string, note: string): MishapRef {
  return { launchTag, mission, url, note };
}

function basic(
  id: string,
  name: string,
  role: string,
  mechanism: string,
  signature: string,
  p: number,
  dynamicsSceneId: SceneId,
  mishaps: MishapRef[],
): BasicEvent {
  return { kind: "basic", id, name, role, mechanism, signature, p, dynamicsSceneId, mishaps };
}

function gate(
  id: string,
  name: string,
  role: string,
  kind: GateNode["gate"],
  children: FaultNode[],
  extra: { k?: number; ccfGroup?: string } = {},
): GateNode {
  return { kind: "gate", id, name, role, gate: kind, children, ...extra };
}

const FAA_FLIGHT1 = mishap(
  "2023-F05",
  "Starship Flight 1",
  "https://www.faa.gov/newsroom/faa-closes-spacex-starship-mishap-investigation",
  "FAA closure: multiple root causes, engines out, failed stage separation, and vehicle breakup.",
);
const FAA_FLIGHT1_LETTER = mishap(
  "2023-F05",
  "Starship Flight 1",
  "https://www.faa.gov/media/70901",
  "FAA letter: pad deck failure, trajectory deviation, flight termination, and breakup.",
);
const FAA_FLIGHT7 = mishap(
  "2025-F01",
  "Starship Flight 7",
  "https://www.faa.gov/newsroom/statements/general-statements",
  "FAA probable cause: stronger than anticipated vibrations leading to propulsion hardware failure.",
);
const FAA_FLIGHT8 = mishap(
  "2025-F03",
  "Starship Flight 8",
  "https://www.faa.gov/newsroom/statements/general-statements",
  "FAA probable cause: Raptor hardware failure causing inadvertent propellant mixing and ignition.",
);
const FAA_FLIGHT9 = mishap(
  "2025-U02",
  "Starship Flight 9",
  "https://www.faa.gov/newsroom/statements/general-statements",
  "FAA probable cause: failure of a fuel component. The booster later broke up at landing-burn start.",
);
const FAA_FLIGHT12 = mishap(
  "2026-U02",
  "Starship Flight 12",
  "https://www.faa.gov/newsroom/statements/general-statements",
  "FAA probable causes: heat effects on propulsion hardware and erroneous engine alarm settings.",
);
const ORB3 = mishap(
  "2014-F02",
  "Antares Orb-3",
  "https://www.nasa.gov/wp-content/uploads/2015/01/orb3_irt_execsumm_0.pdf",
  "NASA IRT: AJ26 LOX turbopump explosion on Main Engine 1.",
);
const CRS7 = mishap(
  "2015-F02",
  "Falcon 9 CRS-7",
  "https://www.nasa.gov/wp-content/uploads/2018/03/public_summary_nasa_irt_spacex_crs-7_final.pdf",
  "NASA IRT: industrial-grade rod end in the upper-stage helium COPV strut load path.",
);
const AMOS6 = mishap(
  "2016-E01",
  "Falcon 9 Amos-6",
  "https://www.faa.gov/sites/faa.gov/files/2022-01/2013_2021_chronology.pdf",
  "FAA chronology of the pad static-fire explosion that destroyed Amos-6.",
);
const NS23 = mishap(
  "2022-A20",
  "New Shepard NS-23",
  "https://www.faa.gov/newsroom/faa-closes-blue-origin-mishap-investigation",
  "FAA: structural failure of an engine nozzle. The capsule abort succeeded.",
);
const PROTON_GYRO = mishap(
  "2013-F02",
  "Proton-M / GLONASS",
  "https://spacenews.com/36336roscosmos-fingers-botched-sensor-installation-in-july-2-proton-failure/",
  "Roscosmos: yaw-axis angular-velocity sensors installed 180 degrees inverted.",
);
const ARIANE501 = mishap(
  "1996-F03",
  "Ariane 5 Flight 501",
  "https://esamultimedia.esa.int/docs/esa-x-1819eng.pdf",
  "ESA inquiry: both inertial reference systems shut down after a software operand error.",
);
const SS520 = mishap(
  "2017-F01",
  "SS-520 No. 4",
  "https://www.isas.jaxa.jp/en/topics/files/20170213_SS-520_EN.pdf",
  "JAXA: cable damage, loss of the 28 V bus, and telemetry dropout before second-stage ignition.",
);
const CRS16 = mishap(
  "2018-101",
  "Falcon 9 CRS-16",
  "https://spacenews.com/spacex-landing-mishap-wont-affect-upcoming-launches/",
  "Grid-fin hydraulic pump stall. The booster missed LZ-1 and landed in the water.",
);
const COLUMBIA = mishap(
  "2003-003",
  "STS-107 Columbia",
  "https://ntrs.nasa.gov/citations/20030093634",
  "CAIB: foam debris damaged the left wing, and the orbiter was lost on reentry.",
);
const BOOSTER10 = mishap(
  "2024-U01",
  "Starship Flight 3 / Booster 10",
  "https://ll.thespacedevs.com/2.3.0/landings/1275/?format=json",
  "LL2: Booster 10 landing burn failed over the Gulf.",
);
const BOOSTER14 = mishap(
  "2025-U02",
  "Starship Flight 9 / Booster 14-2",
  "https://ll.thespacedevs.com/2.3.0/landings/1602/?format=json",
  "LL2: Booster 14-2 disintegrated at landing-burn start.",
);

export const ROCKET_TREE: FaultNode = gate(
  "lov",
  TOP_EVENT_NAME,
  "The mission is lost when propulsion, tanks and structure, guidance, or entry and recovery can no longer complete ascent or landing.",
  "OR",
  [
    gate(
      "propulsion",
      "Propulsion Cluster",
      "Full-flow staged-combustion methalox engines. Landing uses a small lit set, so a powerhead, valve, igniter, or gimbal fault on that set sits close to a single-point loss. Ascent keeps a compact 2-of-3 engine-out stand-in for exhausting the cluster budget.",
      "OR",
      [
        gate(
          "powerhead",
          "FFSC powerhead and landing-burn path",
          "Any one of these hardware faults can take out a lit landing engine or dump propellant into a fire.",
          "OR",
          [
            basic(
              "frPreburner",
              "Fuel-rich preburner",
              "The fuel-rich preburner burns a methane-rich mix and drives the methane turbopump turbine.",
              "A cracked liner, injector blockage, or unstable burn can melt the turbine inlet or starve the fuel pump.",
              "Fuel-pump discharge pressure falls, turbine inlet temperature runs away, and the thrust residual opens.",
              0.00045,
              "diagRes",
              [FAA_FLIGHT7, FAA_FLIGHT8],
            ),
            basic(
              "oxPreburner",
              "Oxidizer-rich preburner",
              "The oxidizer-rich preburner burns an oxygen-rich mix and drives the LOX turbopump turbine.",
              "Hot oxygen attack, injector erosion, or a hard start can burn through the turbine or dump metal into the pump.",
              "LOX pump speed and discharge pressure drop together, and chamber pressure follows within a few samples.",
              0.00045,
              "engine",
              [FAA_FLIGHT8, FAA_FLIGHT12],
            ),
            basic(
              "loxTurbopump",
              "LOX turbopump",
              "The LOX turbopump raises liquid oxygen from tank pressure to chamber pressure.",
              "Bearing wear, cavitation, or a rub can unbalance the rotor and rupture the pump housing.",
              "Pump speed spikes or collapses, LOX inlet pressure oscillates, and axial vibration rises.",
              0.00055,
              "fatMiner",
              [ORB3, FAA_FLIGHT8],
            ),
            basic(
              "ipsSeal",
              "Interpropellant seal",
              "The interpropellant seal keeps methane and oxygen from meeting inside the turbopump stack.",
              "A worn or cracked seal lets the two propellants mix in a hot cavity and ignite.",
              "Seal-cavity pressure and temperature jump, then both pump speeds diverge as the fire eats the stack.",
              0.00035,
              "diagRes",
              [FAA_FLIGHT8, FAA_FLIGHT9],
            ),
            basic(
              "ch4Turbopump",
              "Methane turbopump",
              "The methane turbopump raises liquid methane from tank pressure to chamber and regen-circuit pressure.",
              "Cavitation, a cracked inducer, or turbine blade loss drops fuel flow and can shed debris into the chamber.",
              "Fuel flow and pump speed fall, regen jacket outlet temperature climbs, and chamber pressure sags.",
              0.0005,
              "propNozzle",
              [FAA_FLIGHT9, FAA_FLIGHT7],
            ),
            basic(
              "chamberRegen",
              "Chamber and regen cooling",
              "The main chamber burns the mixed propellants, and methane in the regen channels keeps the wall below melt.",
              "A blocked channel, liner crack, or film-cooling loss lets the wall burn through or dump unburned propellant.",
              "Chamber pressure drops, regen outlet temperature spikes, and the thrust residual opens.",
              0.0004,
              "loadEnv",
              [NS23, FAA_FLIGHT12],
            ),
            basic(
              "mainOxValve",
              "Main oxidizer valve",
              "The main oxidizer valve admits LOX to the chamber and preburners on the commanded schedule.",
              "A stuck-closed valve starves the burn. A stuck-open or leaking valve floods oxygen after cutoff.",
              "Valve position disagrees with command, LOX flow stays at zero or stays high after cutoff, and ignition confirmation fails.",
              0.0003,
              "loopSample",
              [FAA_FLIGHT9, BOOSTER10],
            ),
            basic(
              "mainFuelValve",
              "Main fuel valve",
              "The main fuel valve admits methane to the chamber, regen circuit, and fuel-rich preburner.",
              "A slow or stuck valve delays fuel, drives a hard start, or leaves a fuel-rich fire after shutdown.",
              "Fuel flow lags the command, chamber pressure rise is late, and the mixture-ratio residual opens.",
              0.0003,
              "diagDelay",
              [FAA_FLIGHT9, FAA_FLIGHT8],
            ),
            basic(
              "igniterRelight",
              "Igniter and relight",
              "The torch igniter lights the preburners and chamber, including the landing relight.",
              "A wet igniter, failed spark, or cold soak can leave the landing burn unlit.",
              "Igniter chamber pressure never rises, main-chamber pressure stays at tank pressure, and the relight timer expires.",
              0.0006,
              "diagDelay",
              [BOOSTER10, FAA_FLIGHT1],
            ),
            basic(
              "tvcGimbal",
              "TVC gimbal actuator",
              "The thrust-vector actuator swivels the engine so the thrust line can cancel torque.",
              "A seized bearing, lost hydraulic or electric drive, or a stuck valve leaves the nozzle at a fixed angle.",
              "Gimbal angle stops tracking command, body rates grow, and the torque residual separates from wind.",
              0.0004,
              "turnGimbal",
              [CRS16, FAA_FLIGHT1],
            ),
          ],
        ),
        gate(
          "ascentCluster",
          "Ascent engine-out budget",
          "This 2-of-3 gate is a lab stand-in for a booster cluster that can spare some engines. The cluster is lost when two of the three representative strings fail. A shared feed or pad shock is the common-cause path.",
          "K_OF_N",
          [
            basic(
              "ascentEngA",
              "Ascent engine string A",
              "One representative ascent engine that can shut down without losing the booster if the other strings stay lit.",
              "A contained shutdown, sensor trip, or local fire takes this string out of the cluster count.",
              "That engine's chamber pressure drops to zero while neighboring engines stay up, and the cluster thrust steps down.",
              0.012,
              "sysKofN",
              [FAA_FLIGHT1, FAA_FLIGHT7],
            ),
            basic(
              "ascentEngB",
              "Ascent engine string B",
              "A second representative ascent engine in the same cluster vote.",
              "The same contained shutdown modes as string A, counted separately so engine-out can be seen.",
              "Chamber pressure on this string falls, and the remaining engines throttle up if the cluster still has margin.",
              0.012,
              "sysKofN",
              [FAA_FLIGHT1, FAA_FLIGHT8],
            ),
            basic(
              "ascentEngC",
              "Ascent engine string C",
              "A third representative ascent engine. Two failed strings exhaust this lab engine-out budget.",
              "A third contained shutdown, or a shared cause that takes two strings together, drops cluster thrust below the climb requirement.",
              "Two or more chamber-pressure traces go to zero, and acceleration falls through the guidance gate.",
              0.012,
              "sysKofN",
              [FAA_FLIGHT8, FAA_FLIGHT12],
            ),
          ],
          { k: 2, ccfGroup: "ascent-engines" },
        ),
      ],
    ),
    gate(
      "tanks",
      "Tanks and Structures",
      "Cryogenic tanks, COPVs, pressurization, header transfer, and hot-stage hardware. Several of these are single-point loads on the stack.",
      "OR",
      [
        basic(
          "cryoTankBuckle",
          "Cryo tank weld and buckling",
          "The stainless cryo tanks carry propellant and also act as the vehicle structure.",
          "A weld defect, under-pressure, or high qα bending can buckle the barrel or open a seam.",
          "Tank pressure falls, skin strain gauges jump, and the stack attitude diverges as the barrel folds.",
          0.00025,
          "loadQAlpha",
          [FAA_FLIGHT1_LETTER, FAA_FLIGHT1],
        ),
        basic(
          "copvStrut",
          "COPV overwrap and strut",
          "Composite overwrapped pressure vessels store helium or other pressurant, held by struts in the tank.",
          "A weak strut, liner buckle, or overwrap crack can release the COPV and rupture the tank.",
          "COPV pressure collapses, tank ullage pressure spikes, and the stage breaks up within seconds.",
          0.0002,
          "fatMargin",
          [CRS7, AMOS6],
        ),
        basic(
          "autogenousPress",
          "Autogenous pressurization valve",
          "Hot gas tapped from the engines keeps tank ullage pressure up as the liquid drains.",
          "A stuck press valve, iced sense line, or collapsed diffuser lets ullage pressure sag until the pumps cavitate.",
          "Ullage pressure falls through the floor, pump inlet pressure follows, and both turbopumps cavitate.",
          0.00035,
          "turnSlosh",
          [AMOS6, CRS7],
        ),
        basic(
          "headerTransfer",
          "Header tank transfer",
          "Header tanks hold the landing propellant so the mains can stay settled or empty.",
          "A failed transfer valve, blocked line, or unported header leaves the landing engines dry.",
          "Header level stays high or empty against the plan, landing-engine inlet pressure is low, and relight fails.",
          0.0004,
          "mass",
          [BOOSTER10, BOOSTER14],
        ),
        basic(
          "hotStageSep",
          "Hot-stage separation",
          "Hot staging lights the ship engines while the booster is still thrusting, then the clamp ring releases.",
          "A stuck clamp, late ship ignition, or plume recirculation can fail separation or damage the booster dome.",
          "Separation switches stay closed, ship acceleration does not rise, and booster rates jump at the planned sep time.",
          0.0003,
          "propStage",
          [FAA_FLIGHT1, FAA_FLIGHT1_LETTER],
        ),
        basic(
          "ullageCollapse",
          "Ullage collapse and feed unport",
          "Settled liquid must stay over the feed outlet through turns, slosh, and landing flip.",
          "A hard slew or vent fault can uncover the outlet and ingest gas into the pump.",
          "Pump inlet pressure chatters, flow drops, and the IMU sees a sudden thrust dip during the maneuver.",
          0.00028,
          "turnSlosh",
          [BOOSTER14, FAA_FLIGHT9],
        ),
      ],
    ),
    gate(
      "gnc",
      "GNC and Avionics",
      "Triple-redundant flight computers and IMUs, plus the radar altimeter and the avionics power bus.",
      "OR",
      [
        gate(
          "fcVote",
          "Flight computer 2-of-3 vote",
          "The vehicle stays controllable while two of three flight computers agree. The vote is lost when two computers fail. A shared bus or software load is the common-cause path.",
          "K_OF_N",
          [
            basic(
              "fcA",
              "Flight computer A",
              "One of three flight computers that vote the guidance and engine commands.",
              "A processor halt, memory fault, or power dip takes this lane out of the vote.",
              "Lane A heartbeat stops, and the remaining two lanes continue if they still agree.",
              0.0008,
              "sysParallel",
              [ARIANE501, SS520],
            ),
            basic(
              "fcB",
              "Flight computer B",
              "The second voting flight computer.",
              "The same halt and memory modes as lane A, counted separately.",
              "Lane B heartbeat stops. A second failed lane drops the vote.",
              0.0008,
              "sysParallel",
              [ARIANE501, FAA_FLIGHT12],
            ),
            basic(
              "fcC",
              "Flight computer C",
              "The third voting flight computer.",
              "A third independent halt, or a shared cause that takes two lanes, ends command authority.",
              "Two heartbeats are gone, command outputs freeze or disagree, and the vehicle leaves the corridor.",
              0.0008,
              "sysParallel",
              [ARIANE501, SS520],
            ),
          ],
          { k: 2, ccfGroup: "flight-computers" },
        ),
        gate(
          "imuVote",
          "IMU 2-of-3 vote",
          "Three inertial measurement units feed the navigation filter. Two failed or inverted units defeat majority vote.",
          "K_OF_N",
          [
            basic(
              "imuA",
              "IMU A",
              "One inertial unit measuring specific force and body rates.",
              "Bias runaway, a hard fail, or a mounting error that flips a rate sign.",
              "IMU A disagrees with the voted rate, and the innovation residual on that lane opens.",
              0.0007,
              "vehEstimate",
              [PROTON_GYRO, ARIANE501],
            ),
            basic(
              "imuB",
              "IMU B",
              "The second inertial unit in the vote.",
              "The same bias, fail, and installation modes as IMU A.",
              "IMU B residual opens. One bad unit can still be voted out.",
              0.0007,
              "diagRes",
              [PROTON_GYRO, ARIANE501],
            ),
            basic(
              "imuC",
              "IMU C",
              "The third inertial unit. Two bad units leave no majority.",
              "A second failed or inverted unit makes the vote follow the bad pair, as on Proton in 2013.",
              "Two IMU residuals agree with each other and disagree with the filter, and attitude diverges.",
              0.0007,
              "vehEstimate",
              [PROTON_GYRO, ARIANE501],
            ),
          ],
          { k: 2, ccfGroup: "imu-cluster" },
        ),
        basic(
          "radarAltimeter",
          "Radar altimeter and plume dropout",
          "The radar altimeter measures height above the pad or deck through dust and plume.",
          "Plume attenuation, a failed antenna, or a late lock leaves the landing burn without a height.",
          "Radar height freezes or drops out while the IMU still integrates, and the NIS gate trips.",
          0.0009,
          "diagRes",
          [BOOSTER10, CRS16],
        ),
        basic(
          "avionicsPower",
          "Avionics power bus",
          "The 28 V class bus feeds computers, IMUs, valves, and radios.",
          "A short, open feeder, or battery collapse drops the bus and takes every voter with it.",
          "Bus voltage falls, several heartbeats stop together, and telemetry drops.",
          0.00022,
          "sysSeries",
          [SS520, FAA_FLIGHT1],
        ),
      ],
    ),
    gate(
      "recovery",
      "Entry and Recovery",
      "Heat-shield tiles, flaps, grid fins or equivalent aero surfaces, landing legs, and catch hardware.",
      "OR",
      [
        basic(
          "tpsTiles",
          "TPS heat-shield tiles",
          "Windward tiles take entry heat so the steel hull stays below its limit.",
          "A missing tile, cracked attachment, or gap filler loss lets plasma reach the structure.",
          "Local temperature sensors spike, and after entry the hull shows a hot spot or burn-through.",
          0.0007,
          "loadEnv",
          [COLUMBIA, FAA_FLIGHT12],
        ),
        basic(
          "flapActuator",
          "Ship flap actuator",
          "Ship flaps trim angle of attack and bank through entry.",
          "A seized hinge, lost drive, or thermal jam leaves a flap fixed and the ship unable to hold attitude.",
          "Flap angle stops tracking, body rates grow, and the entry corridor residual opens.",
          0.0005,
          "turnGimbal",
          [COLUMBIA, FAA_FLIGHT1],
        ),
        basic(
          "gridFinActuator",
          "Booster aero actuator",
          "Booster grid fins or equivalent surfaces steer the return through the atmosphere.",
          "A stalled hydraulic pump or jammed fin leaves the booster rolling through descent.",
          "Fin angle freezes, roll rate runs away, and the landing target is missed.",
          0.00055,
          "vehAuto",
          [CRS16, BOOSTER10],
        ),
        basic(
          "landingLeg",
          "Landing leg",
          "Ship or booster legs take the touchdown stroke and keep the vehicle upright.",
          "A failed lock, crushed cartridge, or late deploy leaves a leg short and the vehicle tips.",
          "Leg deploy switches disagree, touchdown acceleration is uneven, and tilt grows after contact.",
          0.00065,
          "desMiss",
          [CRS16, BOOSTER10],
        ),
        basic(
          "catchHardware",
          "Catch hardware",
          "Tower arms and booster catch pins take the load when the booster is caught instead of landing on legs.",
          "A missed pin engagement, late arm close, or overload can drop or strike the booster.",
          "Catch-pin switches stay open, arm load cells do not rise, and the booster continues down.",
          0.0005,
          "desMiss",
          [FAA_FLIGHT1, BOOSTER14],
        ),
      ],
    ),
  ],
);

export const BASIC_EVENTS = walkTreeBasics(ROCKET_TREE);

function walkTreeBasics(node: FaultNode): BasicEvent[] {
  if (node.kind === "basic") return [node];
  return node.children.flatMap(walkTreeBasics);
}

export const BASIC_EVENT_COUNT = BASIC_EVENTS.length;
