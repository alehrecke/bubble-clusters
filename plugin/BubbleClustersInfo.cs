using System;
using System.Drawing;
using Grasshopper.Kernel;

namespace BubbleClusters
{
    // Plugin identity. The class/file keep the old name; the Id must never change (saved .gh files reference it).
    public class BubbleClustersInfo : GH_AssemblyInfo
    {
        public override string Name { get { return "Pneuhaus"; } }
        public override string Description
        {
            get { return "Pneuhaus form-finding tools. Bubbles: physically accurate soap-bubble clusters (minimum film area at fixed volumes, so Plateau's laws come out of the solve). Physarum: slime-mould and Steiner-tree branching networks, and tubes around them. Inflatables: two flat sheets welded along lines that inflate into a target surface."; }
        }
        public override Guid Id { get { return new Guid("6d1f3b9e-2c4a-4f7e-9b1d-3a5c8e2f7041"); } }
        public override string AuthorName { get { return "August Lehrecke / Pneuhaus"; } }
        public override string AuthorContact { get { return "github.com/alehrecke/bubble-clusters"; } }
        public override string Version { get { return "0.8.0"; } }
        public override Bitmap Icon { get { return null; } }
    }
}
