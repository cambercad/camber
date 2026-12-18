using System.Collections.Concurrent;
using GeoCore;

namespace CSG
{
    public class NewPointCreator
    {
        private static readonly ConcurrentBag<NewPointCreator> Pool = new();

        private Dictionary<Rat3Hybrid, int> pointToIndex = new Dictionary<Rat3Hybrid, int>();
        private List<Rat3Hybrid> points = new List<Rat3Hybrid>();
        private int originalPointCount = 0;

        public NewPointCreator()
        {
        }

        public static NewPointCreator Rent()
        {
            if (Pool.TryTake(out var creator))
                return creator;
            return new NewPointCreator();
        }

        /// <summary>
        /// Returns a creator after Resolve finished. Abandons the exported point list to the
        /// caller and keeps dictionary capacity for the next Boolean.
        /// </summary>
        public static void Return(NewPointCreator creator)
        {
            if (creator == null) return;
            // ExportPoints hands out the live list; replace it so Clear cannot wipe caller mesh points.
            int capacity = Math.Max(16, creator.points.Count);
            creator.points = new List<Rat3Hybrid>(capacity);
            creator.pointToIndex.Clear();
            creator.originalPointCount = 0;
            Pool.Add(creator);
        }

        /// <summary>
        /// Clears dictionary/list for reuse when the point list is not shared with callers.
        /// </summary>
        public void Clear()
        {
            pointToIndex.Clear();
            points.Clear();
            originalPointCount = 0;
        }

        public List<Rat3Hybrid> GetPoints()
        {
            return points;
        }

        public void EndInitialize()
        {
            originalPointCount = points.Count;
        }

        public Rat3Hybrid GetPoint(int index)
        {
            return points[index];
        }

        public int GetIndex(Rat3Hybrid p, out bool pointIsDuplicate)
        {
            p.Simplify();

            int id;
            if (pointToIndex.TryGetValue(p, out id))
            {
                pointIsDuplicate = true;
                return id;
            }

            pointIsDuplicate = false;
            var copy = new Rat3Hybrid(p);
            id = points.Count;
            pointToIndex.Add(copy, id);

#if DEBUG
            for (int i = 0; i < points.Count; i++)
                if (points[i].Equals(copy))
                    throw new Exception();
#endif

            points.Add(copy);
            return id;
        }

        public int GetIndex(Rat3Hybrid pt)
        {
            pt.Simplify();

            int id;
            if (pointToIndex.TryGetValue(pt, out id))
                return id;

            var copy = new Rat3Hybrid(pt);
            id = points.Count;
            pointToIndex.Add(copy, id);

#if DEBUG
            for (int i = 0; i < points.Count; i++)
                if (points[i].Equals(copy))
                    throw new Exception();
#endif

            points.Add(copy);
            return id;
        }

        /// <summary>
        /// Returns the live point list. Resolve may still read it after export (triangulate);
        /// <see cref="Return"/> detaches before pooling so later Clears cannot mutate caller meshes.
        /// </summary>
        public List<Rat3Hybrid> ExportPoints()
        {
            return points;
        }
    }
}
