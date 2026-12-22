-- Flight Reconstruction Lab catalog. Series payloads live in R2, not in D1.
CREATE TABLE IF NOT EXISTS flights (
  flight_id TEXT PRIMARY KEY,
  vehicle TEXT NOT NULL,
  kind TEXT NOT NULL,
  rocket TEXT,
  mission TEXT NOT NULL,
  launch_utc TEXT,
  booster_serial TEXT,
  landing_type TEXT,
  landing_site TEXT,
  landing_outcome TEXT,
  source_url TEXT,
  booster_touchdown_t_s REAL,
  visibility TEXT NOT NULL CHECK (visibility IN ('public', 'private')),
  r2_key TEXT NOT NULL,
  meta_json TEXT NOT NULL,
  created_at TEXT NOT NULL DEFAULT (datetime('now'))
);

CREATE INDEX IF NOT EXISTS idx_flights_visibility_vehicle_launch
  ON flights (visibility, vehicle, launch_utc);
