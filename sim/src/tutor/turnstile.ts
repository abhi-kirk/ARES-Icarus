// The browser check that runs once before the page asks for a session cookie.
// The token goes to the Worker. The Worker is the only caller of siteverify.

const SCRIPT = "https://challenges.cloudflare.com/turnstile/v0/api.js?render=explicit";
const CHECK = "The browser check did not pass. Try again.";

type TurnstileApi = {
  render: (
    element: HTMLElement,
    options: {
      sitekey: string;
      action: string;
      appearance: "interaction-only";
      theme: "dark";
      callback: (token: string) => void;
      "error-callback": () => void;
      "expired-callback": () => void;
    },
  ) => string;
  reset: (widgetId: string) => void;
};

declare global {
  interface Window {
    turnstile?: TurnstileApi;
  }
}

type Pending = {
  resolve: (token: string) => void;
  reject: (error: Error) => void;
};

let apiPromise: Promise<TurnstileApi> | null = null;
let sitekeyPromise: Promise<string> | null = null;
let widgetId: string | null = null;
let host: HTMLDivElement | null = null;
let pending: Pending | null = null;

function checkError(): Error {
  return new Error(CHECK);
}

function settle(value: string | Error): void {
  const current = pending;
  pending = null;
  if (!current) return;
  if (typeof value === "string") current.resolve(value);
  else current.reject(value);
}

function loadApi(): Promise<TurnstileApi> {
  if (window.turnstile) return Promise.resolve(window.turnstile);
  if (apiPromise) return apiPromise;
  apiPromise = new Promise((resolve, reject) => {
    const onload = "__icarusTurnstileLoaded";
    const win = window as unknown as Record<string, () => void>;
    win[onload] = () => {
      if (window.turnstile) resolve(window.turnstile);
      else {
        apiPromise = null;
        reject(checkError());
      }
    };
    const script = document.createElement("script");
    script.src = `${SCRIPT}&onload=${onload}`;
    script.async = true;
    script.onerror = () => {
      apiPromise = null;
      reject(checkError());
    };
    document.head.appendChild(script);
  });
  return apiPromise;
}

function sitekey(): Promise<string> {
  if (sitekeyPromise) return sitekeyPromise;
  sitekeyPromise = fetch("/api/turnstile")
    .then(async (response) => {
      if (!response.ok) throw checkError();
      const body = (await response.json()) as { sitekey?: unknown };
      if (typeof body.sitekey !== "string" || body.sitekey === "") throw checkError();
      return body.sitekey;
    })
    .catch((error: unknown) => {
      sitekeyPromise = null;
      if (error instanceof Error) throw error;
      throw checkError();
    });
  return sitekeyPromise;
}

function hostElement(): HTMLDivElement {
  if (host) return host;
  const element = document.createElement("div");
  element.className = "turnstile-host";
  document.body.appendChild(element);
  host = element;
  return element;
}

export async function turnstileToken(): Promise<string> {
  if (pending) return Promise.reject(checkError());
  const [api, key] = await Promise.all([loadApi(), sitekey()]);
  return new Promise((resolve, reject) => {
    pending = { resolve, reject };
    const options = {
      sitekey: key,
      action: "session",
      appearance: "interaction-only" as const,
      theme: "dark" as const,
      callback: (token: string) => settle(token),
      "error-callback": () => settle(checkError()),
      "expired-callback": () => settle(checkError()),
    };
    if (widgetId === null) {
      widgetId = api.render(hostElement(), options);
      return;
    }
    api.reset(widgetId);
  });
}
