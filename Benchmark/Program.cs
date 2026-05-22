using BenchmarkDotNet.Attributes;
using BenchmarkDotNet.Running;
using Microsoft.VSDiagnostics;
using Model.Core.CoordinateSystem;
using Model.Core.Matrix;
using Model.Core.Solver;
using Model.Core.Solver.Precondition;
using Model.Fem.Elements;
using Model.Fem.Mesh;
using Telma;



namespace Benchmark
{
    
    [CPUUsageDiagnoser]
    public class FEMBenchmark
    {
        private static string TriangleWithDirichletRobin => """
        3
        0 0
        2 0
        0 2
        1
        0 1 2 0
        3
        0 1 0
        1 2 1
        0 2 2
        """;
        
        [Benchmark(Baseline = true)]
        public void AnalyticalIntegration()
        {


            var mesh = new StringReader(TriangleWithDirichletRobin).ReadMesh2D(
                coordinateSystem: IdentityTransform<Vector2D>.Instance,
                FiniteElements.Triangle.LagrangeCubic,
                FiniteElements.Segment.LagrangeCubic
            );
            static double u(Vector2D p) => p.X * p.X;
            var problem = new EllipticProblem2D(
                Materials: [new(
                Lambda: _ => 1.0,
                Gamma: _ => 1.0,
                Source: p => -2 + p.X * p.X
            )],
                BoundaryConditions: [
                    new BoundaryCondition2D.Dirichlet(Value: (p,_) => u(p)),
                new BoundaryCondition2D.Robin(Beta: (p,_) => 1.0,UBeta: (p,_) => 2.0*p.X/Math.Sqrt(2.0) + p.X*p.X),
                new BoundaryCondition2D.Robin(Beta: (p,_) => 1.0,UBeta: (p,_) => -2.0 * p.X),
                ],
                mesh
            );

            var solver = new EllipticSolver2D(
                DenseMatrix.Factory,
                AnalyticIntegrator2D.Instance,
                new PCGSolver(m => IdentityPreconditioner.Instance)
            );

            var solution = solver.Solve(problem, new ISolver.Params(1e-13, 10000));


        }

       
        [Benchmark]
        public void NumericalIntegration()
        {
            var mesh = new StringReader(TriangleWithDirichletRobin).ReadMesh2D(
                coordinateSystem: IdentityTransform<Vector2D>.Instance,
                FiniteElements.Triangle.LagrangeCubic,
                FiniteElements.Segment.LagrangeCubic
            );
            static double u(Vector2D p) => p.X * p.X;
            var problem = new EllipticProblem2D(
                Materials: [new(
                Lambda: _ => 1.0,
                Gamma: _ => 1.0,
                Source: p => -2 + p.X * p.X
            )],
                BoundaryConditions: [
                    new BoundaryCondition2D.Dirichlet(Value: (p,_) => u(p)),
                new BoundaryCondition2D.Robin(Beta: (p,_) => 1.0,UBeta: (p,_) => 2.0*p.X/Math.Sqrt(2.0) + p.X*p.X),
                new BoundaryCondition2D.Robin(Beta: (p,_) => 1.0,UBeta: (p,_) => -2.0 * p.X),
                ],
                mesh
            );

            var solver = new EllipticSolver2D(
                DenseMatrix.Factory,
                NumericItegrator2D.Instance,
                new PCGSolver(m => IdentityPreconditioner.Instance)
            );

            var solution = solver.Solve(problem, new ISolver.Params(1e-13, 10000));
           
        }
    }

    internal class Program
    {
        static void Main(string[] args)
        {
            
            BenchmarkRunner.Run<FEMBenchmark>();
        }
    }
}
