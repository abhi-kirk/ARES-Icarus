// Rocket Dynamics. One clock per scene. Each scene has a claim, a knob you can drag, and chart columns.

export {
  KNOBS,
  clampNamed,
  type BodyDraw,
  type ChartMarker,
  type Column,
  type ColumnUnit,
  type KnobControl,
  type KnobKey,
  type Knobs,
  type PlotSeries,
  type ReadoutLine,
  type Row,
  type SceneId,
} from "./scenes/types";

export {
  COLUMNS,
  SCENES,
  chartColumns,
  clampKnob,
  columnLabel,
  columnName,
  columnUnit,
  columnWords,
  dragHint,
  durationOf,
  isDescentScene,
  isFrequencyScene,
  isLoopScene,
  isPropellantScene,
  isReliability2Scene,
  isReliabilityScene,
  isStaticChart,
  isTurnScene,
  isVehicleScene,
  sceneById,
  visualContext,
} from "./scenes/catalog";

export {
  axisOf,
  bodyAt,
  chartMarkers,
  plotOf,
  rowAt,
  rowsFor,
  seriesPoints,
  springHeight,
  springRate,
  steppedHeight,
  steppedRate,
  viewSpan,
} from "./scenes/sampling";

export { chatBrief, knobsOf, readout } from "./scenes/controls";
