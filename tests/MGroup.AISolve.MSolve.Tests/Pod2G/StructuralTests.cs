using MGroup.AISolve.MSolve.Tests.Examples;

using Xunit;

namespace MGroup.AISolve.MSolve.Tests.Pod2G
{
    public class StructuralTests
    {
		[Fact(Skip = "Takes too long to complete in Azure DevOps")]
		public static void Elasticity3DTest() => Elasticity3DExample.Run();
    }
}
