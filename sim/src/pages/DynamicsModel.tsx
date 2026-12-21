import * as Popover from "@radix-ui/react-popover";
import { ChevronDown, List, Pause, Play, Volume2, VolumeX } from "lucide-react";
import { useCallback, useEffect, useLayoutEffect, useMemo, useRef, useState, type CSSProperties } from "react";
import { ChartView } from "../ChartView";
import { ChatDock } from "../chat/ChatDock";
import { liveOption, liveSeriesColor } from "../chartOption";
import {
  CHAPTERS,
  chapterForSceneId,
  chaptersForPart,
  nextSceneGlobal,
  pathForEntry,
  prevSceneGlobal,
  readyScenesInChapter,
  type CatalogPart,
} from "../catalog";
import { Essay } from "../Essay";
import { pathForScene } from "../paths";
import { StageHud } from "../stages/StageHud";
import { dragHint, durationOf, isFrequencyScene, isStaticChart, knobsOf, readout, sceneById, type SceneId } from "../scenes";
import { SCENE_VEIL_IN_MS, SCENE_VEIL_OUT_MS, sceneMotionOk } from "../sceneTransition";
import { setKnob, setTime, togglePlay, useKnobs, usePlaying, useScene, useTime } from "../sceneStore";
import { soundOn, toggleSound, unlock } from "../sound";
import { clampSplit, defaultSplit, loadSplit, saveSplit } from "../splitPane";
import { visit } from "../route";
import { Viewport } from "../Viewport";

const HINT_KEY = "icarus-drag-hint";

function beatLabel(name: string): string {
  return name.replace(/^The /, "").replace(/^./, (letter) => letter.toUpperCase());
}

function fillOf(value: number, min: number, max: number): CSSProperties {
  const span = max - min;
  const ratio = span <= 0 ? 0 : Math.min(1, Math.max(0, (value - min) / span));
  return { "--fill": `${(ratio * 100).toFixed(1)}%` } as CSSProperties;
}

function hintStillOn(): boolean {
  try {
    return sessionStorage.getItem(HINT_KEY) !== "1";
  } catch {
    return true;
  }
}

export function DynamicsModel({ open, onClose }: { open: boolean; onClose: () => void }) {
  const time = useTime();
  const scene = useScene();
  const knobs = useKnobs();
  const playing = usePlaying();
  const spec = sceneById(scene);
  const chapter = chapterForSceneId(scene);
  const beats = readyScenesInChapter(chapter.id);
  const sceneIndex = beats.findIndex((item) => item.sceneId === scene);
  const prevBeat = prevSceneGlobal(scene);
  const nextBeat = nextSceneGlobal(scene);
  const prevCrosses = Boolean(prevBeat && prevBeat.chapter.id !== chapter.id);
  const nextCrosses = Boolean(nextBeat && nextBeat.chapter.id !== chapter.id);
  const readingScrollRef = useRef<HTMLDivElement>(null);
  const telemetryRef = useRef<HTMLDivElement>(null);
  const [menuOpen, setMenuOpen] = useState(false);
  const [telemetryScrolls, setTelemetryScrolls] = useState(false);
  const allReadyScenes = useMemo(
    () => CHAPTERS.flatMap((item) => readyScenesInChapter(item.id)),
    [],
  );
  const globalIndex = allReadyScenes.findIndex((item) => item.sceneId === scene);
  const coursePct =
    allReadyScenes.length > 0 && globalIndex >= 0
      ? ((globalIndex + 1) / allReadyScenes.length) * 100
      : 0;
  const partGroups = useMemo(() => {
    const groups: { part: CatalogPart; label: string; chapters: ReturnType<typeof chaptersForPart> }[] = [
      { part: "dynamics", label: "Part I · Flight Dynamics", chapters: chaptersForPart("dynamics") },
      { part: "reliability", label: "Part II · Reliability", chapters: chaptersForPart("reliability") },
    ];
    return groups.filter((group) => group.chapters.length > 0);
  }, []);
  const chartTime = isFrequencyScene(scene) ? 0 : time;
  const live = useMemo(() => liveOption(scene, knobs, chartTime), [scene, knobs, chartTime]);
  const controls = knobsOf(scene, knobs);
  const lines = readout(scene, time, knobs).map((line) => ({
    ...line,
    color: line.column ? liveSeriesColor(scene, line.column) : null,
  }));
  const clock = lines.find((line) => line.name === "Time");
  const meters = lines.filter((line) => line.name !== "Time");
  const meterKey = meters.map((line) => `${line.name}:${line.text}`).join("|");
  const [hintOn, setHintOn] = useState(hintStillOn);
  const forgetHint = useCallback(() => {
    setHintOn(false);
    try {
      sessionStorage.setItem(HINT_KEY, "1");
    } catch {
      // The hint can stay for this visit if storage is blocked.
    }
  }, []);

  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      if (event.code !== "Space") return;
      const target = event.target;
      if (target instanceof HTMLElement) {
        const tag = target.tagName;
        if (tag === "BUTTON" || tag === "TEXTAREA" || tag === "SELECT" || target.isContentEditable) return;
        if (target instanceof HTMLInputElement && target.type !== "range") return;
      }
      event.preventDefault();
      void unlock();
      togglePlay();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, []);
  const [hear, setHear] = useState(soundOn);
  const [stageVeil, setStageVeil] = useState(false);
  const sceneSwitchRef = useRef<number | null>(null);
  const sceneSwitchGen = useRef(0);
  const [prompts, setPrompts] = useState<Record<string, string>>({});
  const remember = useCallback((id: string, prompt: string) => {
    setPrompts((prev) => (prev[id] === prompt ? prev : { ...prev, [id]: prompt }));
  }, []);

  useEffect(() => {
    setPrompts({});
  }, [scene]);

  useEffect(() => {
    const box = readingScrollRef.current;
    if (box) box.scrollTop = 0;
  }, [scene]);

  useLayoutEffect(() => {
    const row = telemetryRef.current;
    if (!row) return;
    const next = row.scrollWidth > row.clientWidth + 1;
    setTelemetryScrolls((prev) => (prev === next ? prev : next));
  }, [scene, meterKey]);

  useEffect(() => {
    return () => {
      if (sceneSwitchRef.current !== null) window.clearTimeout(sceneSwitchRef.current);
    };
  }, []);

  const question = Object.values(prompts).filter(Boolean).join("\n");

  const frameRef = useRef<HTMLDivElement>(null);
  const [readingPx, setReadingPx] = useState(() => loadSplit() ?? 560);
  const [resizing, setResizing] = useState(false);

  useEffect(() => {
    const frame = frameRef.current;
    if (!frame) return;
    const stored = loadSplit();
    const width = frame.getBoundingClientRect().width;
    setReadingPx(stored !== null ? clampSplit(stored, width) : defaultSplit(width));
  }, []);

  useEffect(() => {
    if (!resizing) return;
    const frame = frameRef.current;
    if (!frame) return;

    const onMove = (event: PointerEvent) => {
      const rect = frame.getBoundingClientRect();
      setReadingPx(clampSplit(event.clientX - rect.left, rect.width));
    };

    const onUp = (event: PointerEvent) => {
      setResizing(false);
      const rect = frame.getBoundingClientRect();
      const next = clampSplit(event.clientX - rect.left, rect.width);
      setReadingPx(next);
      saveSplit(next);
    };

    window.addEventListener("pointermove", onMove);
    window.addEventListener("pointerup", onUp);
    window.addEventListener("pointercancel", onUp);
    return () => {
      window.removeEventListener("pointermove", onMove);
      window.removeEventListener("pointerup", onUp);
      window.removeEventListener("pointercancel", onUp);
    };
  }, [resizing]);

  useEffect(() => {
    const onResize = () => {
      const frame = frameRef.current;
      if (!frame) return;
      setReadingPx((prev) => clampSplit(prev, frame.getBoundingClientRect().width));
    };
    window.addEventListener("resize", onResize);
    return () => window.removeEventListener("resize", onResize);
  }, []);

  useEffect(() => {
    requestAnimationFrame(() => window.dispatchEvent(new Event("resize")));
  }, [readingPx]);

  function openScene(id: SceneId) {
    if (id === scene) return;
    if (sceneSwitchRef.current !== null) window.clearTimeout(sceneSwitchRef.current);

    if (!sceneMotionOk()) {
      visit(pathForScene(id));
      return;
    }

    const gen = sceneSwitchGen.current + 1;
    sceneSwitchGen.current = gen;
    setStageVeil(true);
    sceneSwitchRef.current = window.setTimeout(() => {
      if (sceneSwitchGen.current !== gen) return;
      visit(pathForScene(id));
      sceneSwitchRef.current = window.setTimeout(() => {
        if (sceneSwitchGen.current !== gen) return;
        setStageVeil(false);
        sceneSwitchRef.current = null;
      }, SCENE_VEIL_OUT_MS);
    }, SCENE_VEIL_IN_MS);
  }

  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      if (event.key !== "ArrowLeft" && event.key !== "ArrowRight") return;
      if (event.metaKey || event.ctrlKey || event.altKey) return;
      const target = event.target;
      if (target instanceof HTMLElement) {
        const tag = target.tagName;
        if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || target.isContentEditable) return;
      }
      const dest = event.key === "ArrowLeft" ? prevBeat : nextBeat;
      if (!dest?.sceneId) return;
      event.preventDefault();
      openScene(dest.sceneId);
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [prevBeat?.sceneId, nextBeat?.sceneId, scene]);

  return (
    <div
      ref={frameRef}
      className={resizing ? "frame is-resizing" : "frame"}
      style={{ gridTemplateColumns: `${readingPx}px 6px minmax(0, 1fr)` }}
    >
      <a className="skip-link" href="#reading-main">
        Skip to lesson
      </a>
      <main className="reading" id="reading-main" tabIndex={-1}>
        <header className="reading-head">
          <div className="curriculum-bar">
            <Popover.Root open={menuOpen} onOpenChange={setMenuOpen}>
              <Popover.Trigger asChild>
                <button
                  type="button"
                  className="curriculum-trigger"
                  aria-label="Open chapters and scenes"
                >
                  <List size={14} strokeWidth={1.75} aria-hidden="true" />
                  <span>Chapters</span>
                  <ChevronDown size={13} strokeWidth={1.75} aria-hidden="true" />
                </button>
              </Popover.Trigger>
              <Popover.Portal>
                <Popover.Content
                  className="curriculum-popover"
                  align="start"
                  sideOffset={8}
                  collisionPadding={12}
                >
                  <nav aria-label="Course outline">
                    {partGroups.map((group) => (
                      <section className="curriculum-part" key={group.part}>
                        <p className="curriculum-part-label">{group.label}</p>
                        {group.chapters.map((ch, idx) => {
                          const chScenes = readyScenesInChapter(ch.id);
                          const activeCh = ch.id === chapter.id;
                          return (
                            <div
                              className={activeCh ? "curriculum-chapter is-current" : "curriculum-chapter"}
                              key={ch.id}
                            >
                              <a
                                href={chScenes[0] ? pathForEntry(ch.slug, chScenes[0].slug) : "#"}
                                className="curriculum-chapter-title"
                                onClick={(event) => {
                                  if (!chScenes[0]?.sceneId) return;
                                  event.preventDefault();
                                  setMenuOpen(false);
                                  openScene(chScenes[0].sceneId);
                                }}
                              >
                                <span className="curriculum-num">{String(idx + 1).padStart(2, "0")}</span>
                                <span>{beatLabel(ch.title)}</span>
                              </a>
                              <div className="curriculum-scenes">
                                {chScenes.map((entry) => {
                                  const isHere = entry.sceneId === scene;
                                  return (
                                    <button
                                      key={entry.sceneId}
                                      ref={isHere ? (el) => { el?.scrollIntoView({ block: "center" }); } : undefined}
                                      type="button"
                                      className={isHere ? "curriculum-scene is-current" : "curriculum-scene"}
                                      aria-current={isHere ? "page" : undefined}
                                      onClick={() => {
                                        setMenuOpen(false);
                                        openScene(entry.sceneId);
                                      }}
                                    >
                                      {beatLabel(entry.name)}
                                    </button>
                                  );
                                })}
                              </div>
                            </div>
                          );
                        })}
                      </section>
                    ))}
                  </nav>
                </Popover.Content>
              </Popover.Portal>
            </Popover.Root>
            <p className="curriculum-crumb" aria-label="Current location">
              <span className="curriculum-crumb-chapter">{beatLabel(chapter.title)}</span>
              <span className="curriculum-crumb-sep" aria-hidden="true">/</span>
              <span className="curriculum-crumb-scene">{beatLabel(spec.name)}</span>
            </p>
            <span className="curriculum-count" aria-label={`Scene ${sceneIndex + 1} of ${beats.length} in chapter`}>
              {sceneIndex >= 0 ? sceneIndex + 1 : 0} / {beats.length}
            </span>
          </div>
          <div className="course-progress" aria-hidden="true">
            <span style={{ width: `${coursePct.toFixed(1)}%` }} />
          </div>
        </header>
        <div className="reading-scroll" ref={readingScrollRef}>
          <h1>{spec.title}</h1>
          <p className="lede">{spec.lede}</p>
          <Essay scene={scene} knobs={knobs} time={time} onPrompt={remember} />
          <nav className="scene-step" aria-label="Scene progress">
            <button
              type="button"
              className="scene-step-btn"
              disabled={!prevBeat?.sceneId}
              onClick={() => prevBeat?.sceneId && openScene(prevBeat.sceneId)}
            >
              {prevCrosses && prevBeat ? `← Previous: ${beatLabel(prevBeat.name)}` : "Previous"}
            </button>
            <p className="scene-step-progress">
              {sceneIndex >= 0 ? sceneIndex + 1 : 0} / {beats.length}
            </p>
            <button
              type="button"
              className="scene-step-btn"
              disabled={!nextBeat?.sceneId}
              onClick={() => nextBeat?.sceneId && openScene(nextBeat.sceneId)}
            >
              {nextCrosses && nextBeat ? `Next: ${beatLabel(nextBeat.name)} →` : "Next"}
            </button>
          </nav>
        </div>
      </main>

      <div
        className="split-handle"
        role="separator"
        aria-orientation="vertical"
        aria-label="Resize reading panel"
        aria-valuenow={Math.round(readingPx)}
        onPointerDown={(event) => {
          if (event.button !== 0) return;
          event.preventDefault();
          setResizing(true);
          event.currentTarget.setPointerCapture(event.pointerId);
        }}
        onDoubleClick={() => {
          const frame = frameRef.current;
          if (!frame) return;
          const next = defaultSplit(frame.getBoundingClientRect().width);
          setReadingPx(next);
          saveSplit(next);
        }}
      />

      <section className={open ? "stage is-asking" : "stage"}>
        <div className="viewport">
          <div className="viewport-stack">
            <div className="picture">
              <Viewport onBodyDrag={forgetHint} />
              {hintOn ? <p className="drag-hint">{dragHint(scene)}</p> : null}
              <StageHud />
            </div>
            <div className="controls">
              {!isStaticChart(scene) ? (
                <div className="slider-row is-time">
                  <button
                    type="button"
                    className="play-primary"
                    aria-label={playing ? "Pause" : "Play"}
                    aria-pressed={playing}
                    onClick={() => {
                      void unlock();
                      togglePlay();
                    }}
                  >
                    {playing ? <Pause size={14} strokeWidth={2.2} fill="currentColor" /> : <Play size={14} strokeWidth={2.2} fill="currentColor" />}
                  </button>
                  <output className="time-clock" htmlFor="time">
                    {clock?.text}
                  </output>
                  <input
                    id="time"
                    type="range"
                    min={0}
                    max={durationOf(scene)}
                    step={0.01}
                    value={time}
                    aria-label="Time"
                    aria-valuetext={clock?.text}
                    style={fillOf(time, 0, durationOf(scene))}
                    onChange={(event) => {
                      void unlock();
                      setTime(Number(event.target.value));
                    }}
                  />
                  <button
                    type="button"
                    className="play sound"
                    aria-label={hear ? "Sound" : "Muted"}
                    aria-pressed={hear}
                    onClick={() => setHear(toggleSound())}
                  >
                    {hear ? <Volume2 size={15} strokeWidth={1.75} /> : <VolumeX size={15} strokeWidth={1.75} />}
                  </button>
                </div>
              ) : null}
              <div
                className={telemetryScrolls ? "telemetry is-scroll" : "telemetry"}
                ref={telemetryRef}
              >
                {meters.map((line) => (
                  <span className="telemetry-item" key={line.name}>
                    <span className="readout-name">{line.name}</span>
                    <span style={line.color ? { color: line.color } : undefined}>{line.text}</span>
                  </span>
                ))}
              </div>
              {controls.map((knob) => (
                <div className="slider-row" key={knob.key}>
                <div className="knob-name">
                  <label htmlFor={`knob-${knob.key}`}>{knob.label}</label>
                  <output>{knob.show}</output>
                  {knob.aside ? <span className="knob-aside" title={knob.aside}>{knob.aside}</span> : null}
                </div>
                <input
                    id={`knob-${knob.key}`}
                    type="range"
                    min={knob.min}
                    max={knob.max}
                    step={knob.step}
                    value={knob.value}
                    aria-label={knob.label}
                    aria-valuetext={knob.aside ? `${knob.show}, ${knob.aside}` : knob.show}
                    style={fillOf(knob.value, knob.min, knob.max)}
                    onChange={(event) => setKnob(knob.key, Number(event.target.value))}
                  />
                </div>
              ))}
            </div>
            <ChartView
              option={live}
              layoutKey={readingPx}
              sceneKey={scene}
              onScrub={
                isFrequencyScene(scene) || isStaticChart(scene)
                  ? undefined
                  : (next) => {
                      void unlock();
                      setTime(next);
                    }
              }
            />
            <div className={stageVeil ? "stage-veil is-active" : "stage-veil"} aria-hidden />
          </div>
        </div>
        <ChatDock open={open} onClose={onClose} question={question} />
      </section>
    </div>
  );
}
