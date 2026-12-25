import { useEffect, useState } from "react";

export function usePath(): string {
  const [path, setPath] = useState(() => window.location.pathname);

  useEffect(() => {
    const sync = () => setPath(window.location.pathname);
    window.addEventListener("popstate", sync);
    return () => window.removeEventListener("popstate", sync);
  }, []);

  return path;
}

export function useSearch(): string {
  const [search, setSearch] = useState(() => (typeof window !== "undefined" ? window.location.search : ""));

  useEffect(() => {
    const sync = () => setSearch(window.location.search);
    window.addEventListener("popstate", sync);
    return () => window.removeEventListener("popstate", sync);
  }, []);

  return search;
}

export function readSearchParam(search: string, key: string): string | null {
  const val = new URLSearchParams(search).get(key);
  return val && val.trim() !== "" ? val.trim() : null;
}

export function visit(path: string) {
  const here = `${window.location.pathname}${window.location.search}`;
  if (here === path) return;
  window.history.pushState({}, "", path);
  window.dispatchEvent(new PopStateEvent("popstate"));
}

export function follow(event: { preventDefault: () => void }, path: string) {
  event.preventDefault();
  visit(path);
}
