using System.Reactive;
using System.Threading.Tasks;
using App.ViewModels;
using ReactiveUI;
using ReactiveUI.Avalonia;

namespace App.Pages;

public partial class ResultsPage : ReactiveUserControl<MainWindowViewModel>
{
    public ResultsPage()
    {
        InitializeComponent();

        this.WhenActivated(disposables =>
        {
            if (ViewModel is null)
                return;

            var registration = ViewModel.ExportFieldPngInteraction.RegisterHandler(interaction =>
            {
                FieldControl.ExportToPng(interaction.Input);
                interaction.SetOutput(Unit.Default);
                return Task.CompletedTask;
            });

            disposables.Add(registration);
        });
    }
}
