import { useEffect, useRef, useState } from "react";
import { allowanceCopy } from "../allowance";
import { clearSession, openSession } from "../tutor/client";
import { withController, type ControllerName, type FlightCase } from "./case";
import { flightStatus, parseLines, parseSample, type Sample } from "./samples";

export type Join = "insertion" | "return" | "landing";

export type CompareRun = {
  controller: ControllerName;
  samples: Sample[];
};

export type CompareState = {
  running: boolean;
  step: number;
  total: number;
  label: string;
  runs: CompareRun[];
};

const JOIN_FILE: Record<Join, string> = {
  insertion: "/flights/ascent-look.ndjson",
  return: "/flights/entry-look.ndjson",
  landing: "/flights/nominal.ndjson",
};

const COMPARE_ORDER: ControllerName[] = ["pid", "mpc", "scvx"];

function compareOrder(active: ControllerName): ControllerName[] {
  return [active, ...COMPARE_ORDER.filter((item) => item !== active)];
}

function controllerLabel(controller: ControllerName): string {
  if (controller === "pid") return "PID";
  if (controller === "scvx") return "SCvx";
  return "MPC";
}

export function useFlightStream() {
  const [samples, setSamples] = useState<Sample[]>([]);
  const [time, setTime] = useState(0);
  const [playing, setPlaying] = useState(true);
  const [done, setDone] = useState(false);
  const [note, setNote] = useState("");
  const [pending, setPending] = useState(false);
  const [waiting, setWaiting] = useState(false);
  const [compare, setCompare] = useState<CompareState>({
    running: false,
    step: 0,
    total: 3,
    label: "",
    runs: [],
  });

  const samplesRef = useRef<Sample[]>([]);
  const playingRef = useRef(true);
  const doneRef = useRef(false);
  const flownRef = useRef<FlightCase | null>(null);
  const abortRef = useRef<AbortController | null>(null);
  const generation = useRef(0);
  const pendingRef = useRef(false);
  const timeRef = useRef(0);
  const joinRef = useRef<Join>("insertion");
  const compareRef = useRef(false);

  playingRef.current = playing;
  doneRef.current = done;
  timeRef.current = time;

  function keep(next: Sample[]) {
    samplesRef.current = next;
    setSamples(next);
  }

  function halt() {
    abortRef.current?.abort();
    abortRef.current = null;
    compareRef.current = false;
    setCompare((current) => ({ ...current, running: false, label: "" }));
  }

  function loadJoin(next: Join) {
    joinRef.current = next;
    halt();
    const ticket = generation.current + 1;
    generation.current = ticket;
    pendingRef.current = false;
    setPending(false);
    setWaiting(false);
    setNote(next === "landing" ? "" : "This join plays the recorded PID flight.");
    setDone(false);
    doneRef.current = false;
    setCompare({ running: false, step: 0, total: 3, label: "", runs: [] });
    fetch(JOIN_FILE[next])
      .then((response) => response.text())
      .then((text) => {
        if (ticket !== generation.current) return;
        const stored = parseLines(text);
        if (stored.length === 0) return;
        keep(stored);
        setDone(true);
        doneRef.current = true;
        timeRef.current = 0;
        setTime(0);
        playingRef.current = true;
        setPlaying(true);
      })
      .catch(() => {
        if (ticket === generation.current) setNote("The saved flight did not load.");
      });
  }

  async function streamCase(
    next: FlightCase,
    ticket: number,
    controller: AbortController,
    adoptLive: boolean,
    holdPending = false,
  ): Promise<{ samples: Sample[]; error: string | null }> {
    let response: Response;
    try {
      await openSession();
      response = await fetch("/api/flight", {
        method: "POST",
        headers: { "content-type": "application/json" },
        body: JSON.stringify(next),
        signal: controller.signal,
      });
      if (response.status === 401) {
        clearSession();
        await openSession();
        response = await fetch("/api/flight", {
          method: "POST",
          headers: { "content-type": "application/json" },
          body: JSON.stringify(next),
          signal: controller.signal,
        });
      }
    } catch (err) {
      if (ticket !== generation.current) return { samples: [], error: null };
      const check = err instanceof Error && err.message.startsWith("The browser check");
      return { samples: [], error: check ? err.message : "This computer cannot start a new flight." };
    }

    if (ticket !== generation.current) return { samples: [], error: null };
    if (response.status === 429) {
      let busy: string = allowanceCopy.burnBusy;
      try {
        const body = (await response.json()) as { error?: unknown };
        if (typeof body.error === "string" && body.error) busy = body.error;
      } catch {
        // The sentence above is the one the page shows.
      }
      return { samples: [], error: busy };
    }
    if (!response.ok || !response.body) {
      return { samples: [], error: "This computer cannot start a new flight." };
    }

    const reader = response.body.getReader();
    const decoder = new TextDecoder();
    let buffer = "";
    const gathered: Sample[] = [];
    let started = false;

    function adopt(list: Sample[]) {
      if (!adoptLive) return;
      if (!started) {
        started = true;
        if (!holdPending) {
          pendingRef.current = false;
          setPending(false);
        }
        setWaiting(false);
        timeRef.current = 0;
        setTime(0);
        playingRef.current = true;
        setPlaying(true);
      }
      keep(list);
    }

    let flushFrame: number | null = null;
    let dirty = false;

    function flushLive() {
      if (flushFrame !== null) {
        window.cancelAnimationFrame(flushFrame);
        flushFrame = null;
      }
      if (!dirty) return;
      dirty = false;
      adopt(gathered.slice());
    }

    function scheduleAdopt() {
      dirty = true;
      if (flushFrame !== null) return;
      flushFrame = window.requestAnimationFrame(() => {
        flushFrame = null;
        if (ticket !== generation.current || !dirty) return;
        dirty = false;
        adopt(gathered.slice());
      });
    }

    try {
      while (true) {
        const chunk = await reader.read();
        if (ticket !== generation.current) {
          if (flushFrame !== null) window.cancelAnimationFrame(flushFrame);
          return { samples: gathered, error: null };
        }
        if (chunk.done) break;
        buffer += decoder.decode(chunk.value, { stream: true });
        const lines = buffer.split("\n");
        buffer = lines.pop() ?? "";
        let added = false;
        for (const line of lines) {
          const status = flightStatus(line);
          if (status === "waiting") {
            if (adoptLive) setWaiting(true);
            continue;
          }
          if (status === "running") {
            if (adoptLive) setWaiting(false);
            continue;
          }
          if (status === "busy" || status === "failed") {
            if (flushFrame !== null) window.cancelAnimationFrame(flushFrame);
            return {
              samples: gathered,
              error: status === "busy" ? allowanceCopy.burnBusy : "This computer cannot start a new flight.",
            };
          }
          const sample = parseSample(line);
          if (!sample) continue;
          gathered.push(sample);
          added = true;
        }
        if (added) {
          if (!started) flushLive();
          else scheduleAdopt();
        }
      }
      flushLive();
    } catch {
      if (flushFrame !== null) window.cancelAnimationFrame(flushFrame);
      if (ticket !== generation.current) return { samples: gathered, error: null };
      if (gathered.length === 0) {
        return { samples: [], error: "This computer cannot start a new flight." };
      }
    }

    if (ticket !== generation.current) return { samples: gathered, error: null };
    const tail = parseSample(buffer);
    if (tail) {
      gathered.push(tail);
      adopt(gathered.slice());
    }
    if (gathered.length === 0) {
      return { samples: [], error: "This computer cannot start a new flight." };
    }
    return { samples: gathered, error: null };
  }

  async function fly(next: FlightCase) {
    abortRef.current?.abort();
    const controller = new AbortController();
    abortRef.current = controller;
    compareRef.current = false;
    setCompare({ running: false, step: 0, total: 3, label: "", runs: [] });
    const ticket = generation.current + 1;
    generation.current = ticket;
    flownRef.current = next;
    pendingRef.current = true;
    setPending(true);
    setWaiting(false);
    setDone(false);
    playingRef.current = false;
    setPlaying(false);
    doneRef.current = false;
    setNote("");

    const result = await streamCase(next, ticket, controller, true);
    if (ticket !== generation.current) return;
    if (result.error) {
      pendingRef.current = false;
      setPending(false);
      setWaiting(false);
      setNote(result.error);
      setDone(true);
      doneRef.current = true;
      return;
    }
    if (result.samples.length > 0) keep(result.samples);
    pendingRef.current = false;
    setPending(false);
    setWaiting(false);
    setDone(true);
    doneRef.current = true;
  }

  async function compareAll(base: FlightCase) {
    abortRef.current?.abort();
    const controller = new AbortController();
    abortRef.current = controller;
    compareRef.current = true;
    const ticket = generation.current + 1;
    generation.current = ticket;
    flownRef.current = base;
    const order = compareOrder(base.simulation.controller);
    const runs: CompareRun[] = [];
    setCompare({ running: true, step: 1, total: order.length, label: controllerLabel(order[0]), runs: [] });
    pendingRef.current = true;
    setPending(true);
    setWaiting(false);
    setDone(false);
    playingRef.current = false;
    setPlaying(false);
    doneRef.current = false;
    setNote("");

    for (let index = 0; index < order.length; index += 1) {
      if (ticket !== generation.current || controller.signal.aborted) break;
      const name = order[index];
      setCompare({
        running: true,
        step: index + 1,
        total: order.length,
        label: controllerLabel(name),
        runs: runs.slice(),
      });
      setNote(`Running ${index + 1}/${order.length} (${controllerLabel(name)})...`);
      const result = await streamCase(withController(base, name), ticket, controller, index === 0, true);
      if (ticket !== generation.current) return;
      if (result.error) {
        pendingRef.current = false;
        setPending(false);
        setWaiting(false);
        compareRef.current = false;
        setCompare({ running: false, step: index + 1, total: order.length, label: "", runs: runs.slice() });
        setNote(result.error);
        setDone(true);
        doneRef.current = true;
        return;
      }
      runs.push({ controller: name, samples: result.samples });
      if (index === 0) keep(result.samples);
    }

    if (ticket !== generation.current) return;
    compareRef.current = false;
    pendingRef.current = false;
    setPending(false);
    setWaiting(false);
    setCompare({ running: false, step: order.length, total: order.length, label: "", runs: runs.slice() });
    setNote("");
    setDone(true);
    doneRef.current = true;
    if (runs[0]) keep(runs[0].samples);
  }

  function stopCompare() {
    if (!compareRef.current && !pendingRef.current) return;
    halt();
    generation.current += 1;
    pendingRef.current = false;
    setPending(false);
    setWaiting(false);
    setDone(true);
    doneRef.current = true;
    setNote("The comparison stopped.");
  }

  function playRun(controller: ControllerName) {
    const found = compare.runs.find((run) => run.controller === controller);
    if (!found) return;
    keep(found.samples);
    timeRef.current = 0;
    setTime(0);
    playingRef.current = true;
    setPlaying(true);
    setDone(true);
    doneRef.current = true;
  }

  function clearCompare() {
    setCompare({ running: false, step: 0, total: 3, label: "", runs: [] });
  }

  useEffect(() => {
    return () => abortRef.current?.abort();
  }, []);

  return {
    samples,
    time,
    playing,
    done,
    note,
    pending,
    waiting,
    compare,
    samplesRef,
    playingRef,
    doneRef,
    pendingRef,
    timeRef,
    joinRef,
    flownRef,
    setTime,
    setPlaying,
    setNote,
    keep,
    loadJoin,
    fly,
    compareAll,
    stopCompare,
    playRun,
    clearCompare,
    halt,
  };
}
