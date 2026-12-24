import sqlite3, sys
db = sys.argv[1] if len(sys.argv) > 1 else "db3x.db"
con = sqlite3.connect(db)
c = con.cursor()
print("match pairs:", c.execute("select count(*) from matches").fetchone()[0])
print("two_view rows, total inliers:", c.execute("select count(*), sum(rows) from two_view_geometries").fetchone())
# inlier distribution
rows = [r[0] for r in c.execute("select rows from two_view_geometries")]
rows.sort()
import statistics
print(f"inliers/pair: min={rows[0]} med={statistics.median(rows)} max={rows[-1]}")
con.close()